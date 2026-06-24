#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "pcl_conversions/pcl_conversions.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/filters/filter.h"
#include "pcl/filters/passthrough.h"
#include "pcl/filters/crop_box.h"
#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/common/transforms.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <Eigen/Geometry>
#include <deque>
#include <limits>
#include <mutex>
#include <vector>
#include <cmath>

using PC2    = sensor_msgs::msg::PointCloud2;
using PointT = pcl::PointXYZI;

class CloudMergerNode : public rclcpp::Node
{
public:
  CloudMergerNode()
  : Node("cloud_merger_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    this->declare_parameter<std::string>("target_frame", "base_link");
    this->declare_parameter<int>("num_cameras", 4);
    this->declare_parameter<std::vector<std::string>>("camera_names", std::vector<std::string>{});
    this->declare_parameter<double>("publish_rate", 5.0);

    // PassThrough filter — nonaktif by default untuk debug, aktifkan jika cloud sudah OK
    this->declare_parameter<bool>("passthrough_enable", true);
    this->declare_parameter<double>("z_min", 0.05);
    this->declare_parameter<double>("z_max", 2.0);

    // XY CropBox — buang point di luar reliable range Kinect (penting untuk DOR).
    //   Tanpa ini, point > xy_radius masuk map tapi tidak bisa dihapus DOR
    //   (laser scan cap di range_max), → ghost obstacle permanen.
    //   xy_radius disamakan dengan laser range_max agar semua titik yang masuk
    //   map masih berada dalam cakupan ray DOR.
    this->declare_parameter<bool>("xy_crop_enable", true);
    this->declare_parameter<double>("xy_radius", 3.0);

    // Statistical Outlier Removal — aktif by default untuk buang Kinect depth noise
    this->declare_parameter<bool>("sor_enable", true);
    this->declare_parameter<int>("sor_mean_k", 20);
    this->declare_parameter<double>("sor_std_mul", 2.0);

    // VoxelGrid downsample pada merged cloud (0 = nonaktif)
    this->declare_parameter<double>("voxel_leaf_size", 0.03);

    // Buang cloud dari kamera yang stamp-nya lebih tua dari ini (detik).
    this->declare_parameter<double>("stale_timeout_sec", 0.5);

    // Timeout lookup TF sebelum transformPointCloud (detik).
    this->declare_parameter<double>("tf_lookup_timeout_sec", 0.1);

    // Sinkronisasi timestamp antar kamera.
    // sync_delay_sec : berapa detik ke belakang dari "now" yang dijadikan target stamp.
    //   Beri waktu agar semua kamera punya frame di rentang tersebut.
    // sync_tolerance_sec : batas jarak frame ke target_stamp agar dianggap sinkron.
    // max_buffer_sec : berapa detik frame disimpan di deque (pruning lama).
    // min_required_cameras : minimal berapa kamera harus ada (0 = semua harus ada).
    this->declare_parameter<double>("sync_delay_sec", 0.20);
    this->declare_parameter<double>("sync_tolerance_sec", 0.05);
    this->declare_parameter<double>("max_buffer_sec", 0.6);
    this->declare_parameter<int>("min_required_cameras", 0);

    target_frame_ = this->get_parameter("target_frame").as_string();
    num_cameras_  = this->get_parameter("num_cameras").as_int();
    camera_names_ = this->get_parameter("camera_names").as_string_array();
    if (!camera_names_.empty()) {
      num_cameras_ = static_cast<int>(camera_names_.size());
    }
    double rate           = this->get_parameter("publish_rate").as_double();
    z_min_                = this->get_parameter("z_min").as_double();
    z_max_                = this->get_parameter("z_max").as_double();
    passthrough_enable_   = this->get_parameter("passthrough_enable").as_bool();
    xy_crop_enable_       = this->get_parameter("xy_crop_enable").as_bool();
    xy_radius_            = this->get_parameter("xy_radius").as_double();
    sor_enable_           = this->get_parameter("sor_enable").as_bool();
    sor_mean_k_           = this->get_parameter("sor_mean_k").as_int();
    sor_std_mul_          = this->get_parameter("sor_std_mul").as_double();
    voxel_leaf_size_      = this->get_parameter("voxel_leaf_size").as_double();
    stale_timeout_sec_    = this->get_parameter("stale_timeout_sec").as_double();
    tf_lookup_timeout_sec_= this->get_parameter("tf_lookup_timeout_sec").as_double();

    sync_delay_sec_       = this->get_parameter("sync_delay_sec").as_double();
    sync_tolerance_sec_   = this->get_parameter("sync_tolerance_sec").as_double();
    max_buffer_sec_       = this->get_parameter("max_buffer_sec").as_double();
    min_required_cameras_ = this->get_parameter("min_required_cameras").as_int();
    if (min_required_cameras_ <= 0) {
      min_required_cameras_ = num_cameras_;
    }

    merged_pub_     = this->create_publisher<PC2>("/merged_cloud", rclcpp::QoS(10));
    map_filter_pub_ = this->create_publisher<PC2>("/cloud_map_filtered", rclcpp::QoS(10));

    map_sub_ = this->create_subscription<PC2>(
      "/cloud_registered", rclcpp::QoS(10),
      [this](const PC2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZ> cloud, filtered_cloud;
        pcl::fromROSMsg(*msg, cloud);

        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud.makeShared());
        pass.setFilterFieldName("z");
        pass.setFilterLimits(
          static_cast<float>(z_min_),
          static_cast<float>(z_max_));
        pass.filter(filtered_cloud);

        PC2 out;
        pcl::toROSMsg(filtered_cloud, out);
        out.header = msg->header;
        map_filter_pub_->publish(out);
      });

    cloud_buffers_.resize(num_cameras_);

    auto qos_cam = rclcpp::QoS(rclcpp::KeepLast(5))
                     .best_effort()
                     .durability_volatile();

    for (int i = 0; i < num_cameras_; ++i) {
      std::string topic = camera_names_.empty()
        ? "/kinect_" + std::to_string(i) + "/points"
        : "/kinect_" + camera_names_[i] + "/points";
      subs_.push_back(this->create_subscription<PC2>(
        topic, qos_cam,
        [this, i](const PC2::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          cloud_buffers_[i].push_back(msg);
          pruneBufferByNow(cloud_buffers_[i]);
        }));
      RCLCPP_INFO(this->get_logger(), "Subscribing to %s", topic.c_str());
    }

    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      std::bind(&CloudMergerNode::timerCallback, this));

    RCLCPP_INFO(this->get_logger(),
      "Cloud merger started: %d cameras -> /merged_cloud (frame: %s, %.0f Hz)",
      num_cameras_, target_frame_.c_str(), rate);
    RCLCPP_INFO(this->get_logger(),
      "PassThrough %s z=[%.2f, %.2f]  XYCrop %s r=%.2f  SOR %s (mean_k=%d, std=%.1f)  Voxel=%.3f  Stale>%.2fs",
      passthrough_enable_ ? "ON" : "OFF", z_min_, z_max_,
      xy_crop_enable_ ? "ON" : "OFF", xy_radius_,
      sor_enable_ ? "ON" : "OFF", sor_mean_k_, sor_std_mul_,
      voxel_leaf_size_, stale_timeout_sec_);
    RCLCPP_INFO(this->get_logger(),
      "Sync: delay=%.3fs  tolerance=%.3fs  buf=%.2fs  min_cams=%d",
      sync_delay_sec_, sync_tolerance_sec_, max_buffer_sec_, min_required_cameras_);
  }

private:
  // ── Buffer helpers ────────────────────────────────────────────────────────

  rclcpp::Time stampToTime(const builtin_interfaces::msg::Time & stamp) const
  {
    return rclcpp::Time(stamp.sec, stamp.nanosec, RCL_ROS_TIME);
  }

  void pruneBufferByStamp(std::deque<PC2::SharedPtr> & buf,
                          const rclcpp::Time & oldest_allowed)
  {
    if (max_buffer_sec_ <= 0.0) return;
    while (!buf.empty()) {
      rclcpp::Time t = stampToTime(buf.front()->header.stamp);
      if (t < oldest_allowed) {
        buf.pop_front();
      } else {
        break;
      }
    }
  }

  void pruneBufferByNow(std::deque<PC2::SharedPtr> & buf)
  {
    const rclcpp::Time now = this->get_clock()->now();
    const rclcpp::Time oldest = now - rclcpp::Duration::from_seconds(max_buffer_sec_);
    pruneBufferByStamp(buf, oldest);
  }

  // Pilih frame dari buf yang paling dekat ke target_stamp, dengan toleransi.
  // Kembalikan nullptr jika tidak ada frame dalam toleransi.
  PC2::SharedPtr selectClosestCloud(const std::deque<PC2::SharedPtr> & buf,
                                    const rclcpp::Time & target_stamp) const
  {
    PC2::SharedPtr best;
    double best_diff = std::numeric_limits<double>::max();
    for (const auto & msg : buf) {
      rclcpp::Time t = rclcpp::Time(msg->header.stamp.sec,
                                    msg->header.stamp.nanosec, RCL_ROS_TIME);
      double diff = std::abs((t - target_stamp).seconds());
      if (diff < best_diff) {
        best_diff = diff;
        best = msg;
      }
    }
    if (best && best_diff <= sync_tolerance_sec_) {
      return best;
    }
    return nullptr;
  }

  // Pilih frame terbaru dari buf (fallback jika sinkron tidak tersedia).
  PC2::SharedPtr selectNewestCloud(const std::deque<PC2::SharedPtr> & buf) const
  {
    if (buf.empty()) return nullptr;
    return buf.back();
  }

  // ── Timer callback ────────────────────────────────────────────────────────

  void timerCallback()
  {
    const rclcpp::Time now = this->get_clock()->now();

    // Target stamp = now - sync_delay agar semua kamera punya data di sekitarnya.
    const rclcpp::Time target_stamp =
      now - rclcpp::Duration::from_seconds(sync_delay_sec_);

    std::vector<PC2::SharedPtr> selected_clouds(num_cameras_);
    int synced_count = 0;
    int valid_cameras = 0;
    rclcpp::Time newest_stamp = target_stamp;

    {
      std::lock_guard<std::mutex> lock(mutex_);

      // Prune deque semua kamera, lalu copy pointer cloud terpilih. Pekerjaan
      // TF/PCL yang berat dilakukan di luar lock supaya callback kamera tidak
      // tertahan dan frame baru tetap bisa masuk.
      for (int i = 0; i < num_cameras_; ++i) {
        const rclcpp::Time oldest = now - rclcpp::Duration::from_seconds(max_buffer_sec_);
        pruneBufferByStamp(cloud_buffers_[i], oldest);
      }

      for (int i = 0; i < num_cameras_; ++i) {
        const std::string cam_label = camera_names_.empty()
          ? std::to_string(i) : camera_names_[i];

        PC2::SharedPtr cloud = selectClosestCloud(cloud_buffers_[i], target_stamp);
        const bool synced = static_cast<bool>(cloud);
        if (!cloud) {
          // Fallback: ambil frame terbaru jika sync gagal
          cloud = selectNewestCloud(cloud_buffers_[i]);
          if (!cloud) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
              "No cloud from kinect_%s", cam_label.c_str());
            continue;
          }
          RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "kinect_%s: using newest (sync miss)", cam_label.c_str());
        }

        rclcpp::Time cstamp(cloud->header.stamp, now.get_clock_type());
        if (stale_timeout_sec_ > 0.0) {
          const double age = (now - cstamp).seconds();
          if (age > stale_timeout_sec_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
              "Skipping stale cloud from kinect_%s (age=%.2fs > %.2fs)",
              cam_label.c_str(), age, stale_timeout_sec_);
            continue;
          }
        }

        if (synced) {
          synced_count++;
        }
        valid_cameras++;
        selected_clouds[i] = cloud;
        if (cstamp > newest_stamp) {
          newest_stamp = cstamp;
        }
      }
    }

    if (valid_cameras < min_required_cameras_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Merge waiting: valid cameras=%d/%d required=%d",
        valid_cameras, num_cameras_, min_required_cameras_);
      return;
    }

    pcl::PointCloud<PointT>::Ptr merged(new pcl::PointCloud<PointT>());
    int transformed_cameras = 0;

    for (int i = 0; i < num_cameras_; ++i) {
      const auto & cloud = selected_clouds[i];
      if (!cloud) continue;

      const std::string cam_label = camera_names_.empty()
        ? std::to_string(i) : camera_names_[i];

      if (stale_timeout_sec_ > 0.0) {
        rclcpp::Time cstamp(cloud->header.stamp, now.get_clock_type());
        const double age = (now - cstamp).seconds();
        if (age > stale_timeout_sec_) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Skipping stale cloud from kinect_%s after selection (age=%.2fs > %.2fs)",
            cam_label.c_str(), age, stale_timeout_sec_);
          continue;
        }
      }

      const std::string src_frame = cloud->header.frame_id;
      if (!tf_buffer_.canTransform(
            target_frame_, src_frame, cloud->header.stamp,
            rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_))) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "TF not ready kinect_%s (%s -> %s)",
          cam_label.c_str(), src_frame.c_str(), target_frame_.c_str());
        continue;
      }

      try {
        geometry_msgs::msg::TransformStamped ts =
            tf_buffer_.lookupTransform(
              target_frame_, src_frame, cloud->header.stamp,
              rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_));

        const auto & t = ts.transform.translation;
        const auto & r = ts.transform.rotation;
        Eigen::Affine3f tf_mat =
            Eigen::Translation3f(
                static_cast<float>(t.x),
                static_cast<float>(t.y),
                static_cast<float>(t.z)) *
            Eigen::Quaternionf(
                static_cast<float>(r.w),
                static_cast<float>(r.x),
                static_cast<float>(r.y),
                static_cast<float>(r.z));

        pcl::PointCloud<pcl::PointXYZ> tmp_xyz, tmp_clean, tmp_transformed;
        pcl::fromROSMsg(*cloud, tmp_xyz);
        std::vector<int> idx;
        pcl::removeNaNFromPointCloud(tmp_xyz, tmp_clean, idx);
        pcl::transformPointCloud(tmp_clean, tmp_transformed, tf_mat);

        const size_t before_size = merged->points.size();
        for (const auto & p : tmp_transformed.points) {
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
              !(p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)) {
            PointT pi;
            pi.x = p.x;
            pi.y = p.y;
            pi.z = p.z;
            pi.intensity = 255.0f;
            merged->points.push_back(pi);
          }
        }
        if (merged->points.size() > before_size) {
          transformed_cameras++;
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "TF transform failed for kinect_%s: %s", cam_label.c_str(), ex.what());
      }
    }

    if (transformed_cameras < min_required_cameras_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Merge waiting after TF/filter: transformed cameras=%d/%d required=%d",
        transformed_cameras, num_cameras_, min_required_cameras_);
      return;
    }

    if (merged->empty()) return;

    // PassThrough filter (opsional)
    if (passthrough_enable_) {
      pcl::PassThrough<PointT> pass;
      pass.setInputCloud(merged);
      pass.setFilterFieldName("z");
      pass.setFilterLimits(static_cast<float>(z_min_), static_cast<float>(z_max_));
      pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
      pass.filter(*filtered);
      merged = filtered;
      if (merged->empty()) return;
    }

    // XY CropBox — wajib untuk DOR efektif. Buang point yang di luar reliable
    // range Kinect dari base_link, supaya tidak masuk map dan jadi ghost
    // obstacle (laser scan cap di range_max, jadi DOR tidak bisa hapus point
    // yang sudah di luar range itu).
    if (xy_crop_enable_) {
      const float r = static_cast<float>(xy_radius_);
      pcl::CropBox<PointT> cb;
      cb.setInputCloud(merged);
      cb.setMin(Eigen::Vector4f(-r, -r,
        static_cast<float>(passthrough_enable_ ? z_min_ : -1000.0), 1.0f));
      cb.setMax(Eigen::Vector4f( r,  r,
        static_cast<float>(passthrough_enable_ ?  z_max_ :  1000.0), 1.0f));
      pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
      cb.filter(*filtered);
      merged = filtered;
      if (merged->empty()) return;
    }

    // Statistical Outlier Removal
    if (sor_enable_ && merged->size() > static_cast<size_t>(sor_mean_k_)) {
      pcl::StatisticalOutlierRemoval<PointT> sor;
      sor.setInputCloud(merged);
      sor.setMeanK(sor_mean_k_);
      sor.setStddevMulThresh(sor_std_mul_);
      pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
      sor.filter(*filtered);
      merged = filtered;
    }

    if (merged->empty()) return;

    // VoxelGrid downsample
    if (voxel_leaf_size_ > 0.0) {
      pcl::VoxelGrid<PointT> vg;
      vg.setInputCloud(merged);
      const float leaf = static_cast<float>(voxel_leaf_size_);
      vg.setLeafSize(leaf, leaf, leaf);
      pcl::PointCloud<PointT>::Ptr down(new pcl::PointCloud<PointT>());
      vg.filter(*down);
      merged = down;
      if (merged->empty()) return;
    }

    merged->width    = merged->points.size();
    merged->height   = 1;
    merged->is_dense = true;

    PC2 out;
    pcl::toROSMsg(*merged, out);
    // Gunakan target_stamp jika sync berhasil (kamera synced >= min_required),
    // fallback ke newest_stamp dari kamera yang valid.
    out.header.stamp    = (synced_count >= min_required_cameras_)
                          ? target_stamp : newest_stamp;
    out.header.frame_id = target_frame_;
    merged_pub_->publish(out);
  }

  std::string target_frame_;
  int num_cameras_;
  std::vector<std::string> camera_names_;
  bool passthrough_enable_;
  double z_min_, z_max_;
  bool xy_crop_enable_;
  double xy_radius_;
  bool sor_enable_;
  int sor_mean_k_;
  double sor_std_mul_;
  double voxel_leaf_size_;
  double stale_timeout_sec_;
  double tf_lookup_timeout_sec_;
  double sync_delay_sec_;
  double sync_tolerance_sec_;
  double max_buffer_sec_;
  int min_required_cameras_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<PC2>::SharedPtr merged_pub_;
  rclcpp::Publisher<PC2>::SharedPtr map_filter_pub_;
  rclcpp::Subscription<PC2>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<rclcpp::Subscription<PC2>::SharedPtr> subs_;
  std::vector<std::deque<PC2::SharedPtr>> cloud_buffers_;
  std::mutex mutex_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudMergerNode>());
  rclcpp::shutdown();
  return 0;
}
