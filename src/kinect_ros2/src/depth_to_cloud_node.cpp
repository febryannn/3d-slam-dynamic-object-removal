#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"

#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

class DepthToCloudNode : public rclcpp::Node
{
public:
  DepthToCloudNode()
  : Node("depth_to_cloud_node")
  {
    declare_parameter<std::vector<std::string>>(
      "camera_names", std::vector<std::string>{"kiri", "kanan"});
    declare_parameter<double>("min_depth", 0.3);
    declare_parameter<double>("max_depth", 3.0);
    declare_parameter<double>("voxel_leaf_size", 0.03);

    camera_names_ = get_parameter("camera_names").as_string_array();
    min_depth_ = static_cast<float>(get_parameter("min_depth").as_double());
    max_depth_ = static_cast<float>(get_parameter("max_depth").as_double());
    voxel_leaf_size_ = get_parameter("voxel_leaf_size").as_double();

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto info_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    for (const auto & name : camera_names_) {
      auto slot = std::make_shared<CameraSlot>();
      slot->name = name;
      slot->depth_topic = "/kinect_" + name + "/depth/image_raw";
      slot->info_topic = "/kinect_" + name + "/depth/camera_info";
      slot->cloud_topic = "/kinect_" + name + "/points";
      slot->cloud_pub = create_publisher<PointCloud2>(slot->cloud_topic, cloud_qos);

      slot->info_sub = create_subscription<CameraInfo>(
        slot->info_topic, info_qos,
        [slot](CameraInfo::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(slot->mutex);
          slot->latest_info = msg;
        });

      slot->depth_sub = create_subscription<Image>(
        slot->depth_topic, sensor_qos,
        [this, slot](Image::SharedPtr msg) {
          handle_depth(slot, msg);
        });

      RCLCPP_INFO(
        get_logger(), "Depth bridge %s: %s + %s -> %s",
        name.c_str(), slot->depth_topic.c_str(), slot->info_topic.c_str(),
        slot->cloud_topic.c_str());
      slots_.push_back(slot);
    }
  }

private:
  struct CameraSlot
  {
    std::string name;
    std::string depth_topic;
    std::string info_topic;
    std::string cloud_topic;
    CameraInfo::SharedPtr latest_info;
    rclcpp::Subscription<Image>::SharedPtr depth_sub;
    rclcpp::Subscription<CameraInfo>::SharedPtr info_sub;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub;
    std::mutex mutex;
  };

  void handle_depth(const std::shared_ptr<CameraSlot> & slot, const Image::SharedPtr & image)
  {
    CameraInfo::SharedPtr info;
    {
      std::lock_guard<std::mutex> lock(slot->mutex);
      info = slot->latest_info;
    }

    if (!info) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for camera_info on %s", slot->info_topic.c_str());
      return;
    }

    if (info->k[0] == 0.0 || info->k[4] == 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Invalid camera intrinsics for kinect_%s", slot->name.c_str());
      return;
    }

    cv_bridge::CvImageConstPtr depth_ptr;
    try {
      depth_ptr = cv_bridge::toCvShare(image);
    } catch (const cv_bridge::Exception & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Failed to convert depth image from kinect_%s: %s",
        slot->name.c_str(), ex.what());
      return;
    }

    if (depth_ptr->image.type() != CV_16UC1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Unsupported depth encoding from kinect_%s: %s",
        slot->name.c_str(), image->encoding.c_str());
      return;
    }

    const int width = static_cast<int>(image->width);
    const int height = static_cast<int>(image->height);
    const double fx = info->k[0];
    const double fy = info->k[4];
    const double cx = info->k[2];
    const double cy = info->k[5];

    PointCloud2 cloud;
    cloud.header.stamp = image->header.stamp;
    cloud.header.frame_id = image->header.frame_id.empty()
      ? "kinect_" + slot->name + "_depth"
      : image->header.frame_id;
    cloud.height = height;
    cloud.width = width;
    cloud.is_dense = false;
    cloud.is_bigendian = false;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * width;
    cloud.fields.resize(4);
    for (auto & field : cloud.fields) {
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
    }
    cloud.fields[0].name = "x";   cloud.fields[0].offset = 0;
    cloud.fields[1].name = "y";   cloud.fields[1].offset = 4;
    cloud.fields[2].name = "z";   cloud.fields[2].offset = 8;
    cloud.fields[3].name = "rgb"; cloud.fields[3].offset = 12;
    cloud.data.resize(static_cast<size_t>(height) * width * cloud.point_step);

    static constexpr uint32_t kWhite = 0x00FFFFFFu;
    float white_rgb;
    std::memcpy(&white_rgb, &kWhite, sizeof(float));

    auto * data_ptr = cloud.data.data();
    for (int v = 0; v < height; ++v) {
      const auto * depth_row = depth_ptr->image.ptr<uint16_t>(v);
      for (int u = 0; u < width; ++u) {
        uint8_t * pt =
          data_ptr + (static_cast<size_t>(v) * width + u) * cloud.point_step;
        const uint16_t raw = depth_row[u];
        const float z = raw * 0.001f;
        if (raw == 0 || z < min_depth_ || z > max_depth_) {
          const float nan_val = std::numeric_limits<float>::quiet_NaN();
          const float zero = 0.0f;
          std::memcpy(pt + 0, &nan_val, sizeof(float));
          std::memcpy(pt + 4, &nan_val, sizeof(float));
          std::memcpy(pt + 8, &nan_val, sizeof(float));
          std::memcpy(pt + 12, &zero, sizeof(float));
          continue;
        }

        const float x = static_cast<float>((u - cx) / fx) * z;
        const float y = static_cast<float>((v - cy) / fy) * z;
        std::memcpy(pt + 0, &x, sizeof(float));
        std::memcpy(pt + 4, &y, sizeof(float));
        std::memcpy(pt + 8, &z, sizeof(float));
        std::memcpy(pt + 12, &white_rgb, sizeof(float));
      }
    }

    if (voxel_leaf_size_ > 0.0) {
      pcl::PCLPointCloud2::Ptr pcl_in(new pcl::PCLPointCloud2());
      pcl_conversions::toPCL(cloud, *pcl_in);

      pcl::PCLPointCloud2 pcl_filtered;
      pcl::VoxelGrid<pcl::PCLPointCloud2> voxel;
      voxel.setInputCloud(pcl_in);
      const float leaf = static_cast<float>(voxel_leaf_size_);
      voxel.setLeafSize(leaf, leaf, leaf);
      voxel.filter(pcl_filtered);

      PointCloud2 filtered_msg;
      pcl_conversions::fromPCL(pcl_filtered, filtered_msg);
      filtered_msg.header = cloud.header;
      slot->cloud_pub->publish(filtered_msg);
      return;
    }

    slot->cloud_pub->publish(cloud);
  }

  std::vector<std::string> camera_names_;
  std::vector<std::shared_ptr<CameraSlot>> slots_;
  float min_depth_;
  float max_depth_;
  double voxel_leaf_size_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthToCloudNode>());
  rclcpp::shutdown();
  return 0;
}
