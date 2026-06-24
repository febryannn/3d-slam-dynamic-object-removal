#include "kinect_ros2/kinect_ros2_component.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fstream>
#include <cstring>
#include <limits>

using namespace std::chrono_literals;

namespace kinect_ros2
{

KinectRosComponent::KinectRosComponent(const rclcpp::NodeOptions & options)
: Node("kinect_ros2", options),
  fn_ctx_(nullptr),
  fn_dev_(nullptr),
  depth_image_(cv::Mat::zeros(cv::Size(640, 480), CV_16UC1)),
  rgb_image_(cv::Mat::zeros(cv::Size(640, 480), CV_8UC3)),
  freenect_depth_pointer_(nullptr),
  freenect_rgb_pointer_(nullptr),
  depth_flag_(false),
  rgb_flag_(false),
  device_index_(0),
  point_publish_rate_(0.0),
  last_point_publish_time_(0, 0, RCL_ROS_TIME)
{
  // ROS parameter: which physical Kinect to open (0–3), atau by serial string
  this->declare_parameter<int>("device_index", 0);
  this->declare_parameter<std::string>("device_serial", "");
  device_index_ = this->get_parameter("device_index").as_int();
  device_serial_ = this->get_parameter("device_serial").as_string();

  this->declare_parameter<double>("voxel_leaf_size", 0.03);
  voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();

  this->declare_parameter<double>("min_depth", 0.3);   // Kinect v1: reliable dari ~0.3m
  this->declare_parameter<double>("max_depth", 3.0);   // Kinect v1: optimal max range
  min_depth_ = static_cast<float>(this->get_parameter("min_depth").as_double());
  max_depth_ = static_cast<float>(this->get_parameter("max_depth").as_double());

  this->declare_parameter<bool>("depth_only", false);  // true = skip RGB stream
  depth_only_ = this->get_parameter("depth_only").as_bool();

  this->declare_parameter<bool>("publish_depth", true);
  publish_depth_ = this->get_parameter("publish_depth").as_bool();

  this->declare_parameter<bool>("publish_points", true);
  publish_points_ = this->get_parameter("publish_points").as_bool();

  this->declare_parameter<double>("point_publish_rate", 0.0);
  point_publish_rate_ = this->get_parameter("point_publish_rate").as_double();
  if (point_publish_rate_ < 0.0) {
    RCLCPP_WARN(get_logger(), "point_publish_rate < 0, publishing points at sensor rate");
    point_publish_rate_ = 0.0;
  }

  if (device_index_ < 0 || device_index_ > 3) {
    RCLCPP_ERROR(get_logger(), "device_index must be 0-3, got %d", device_index_);
    rclcpp::shutdown();
    return;
  }

  std::string idx_str = std::to_string(device_index_);
  std::string pkg_share = ament_index_cpp::get_package_share_directory("kinect_ros2");

  // Derive a unique camera name from the ROS namespace (e.g. "/kinect_depan" -> "kinect_depan").
  // Falls back to "kinect_<index>" when the node runs without a namespace.
  std::string ns_raw = this->get_namespace();
  std::string cam_name = (ns_raw.size() > 1) ? ns_raw.substr(1) : ("kinect_" + idx_str);

  // Try per-camera calibration files; fall back to the default ones.
  // Lookup order: by camera name (e.g. calibration_rgb_kinect_depan.yaml),
  //               then by device index (e.g. calibration_rgb_0.yaml),
  //               then default (calibration_rgb.yaml).
  auto make_calib_url = [&](const std::string & type) -> std::string {
    std::string per_cam_name = pkg_share + "/cfg/calibration_" + type + "_" + cam_name + ".yaml";
    if (std::ifstream(per_cam_name).good()) {
      return "file://" + per_cam_name;
    }
    std::string per_cam = pkg_share + "/cfg/calibration_" + type + "_" + idx_str + ".yaml";
    if (std::ifstream(per_cam).good()) {
      return "file://" + per_cam;
    }
    return "file://" + pkg_share + "/cfg/calibration_" + type + ".yaml";
  };

  depth_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
    this, cam_name, make_calib_url("depth"));

  rgb_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(
    this, cam_name, make_calib_url("rgb"));

  rgb_info_   = rgb_info_manager_->getCameraInfo();
  depth_info_ = depth_info_manager_->getCameraInfo();
  rgb_info_.header.frame_id   = cam_name + "_rgb";
  depth_info_.header.frame_id = cam_name + "_depth";

  if (publish_depth_) {
    depth_pub_ = image_transport::create_camera_publisher(this, "depth/image_raw");
  }
  if (!depth_only_) {
    rgb_pub_ = image_transport::create_camera_publisher(this, "image_raw");
  }
  if (publish_points_) {
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("points", rclcpp::QoS(10));
  }

  // Pre-allocate cloud message once — avoids per-frame heap allocation
  cloud_msg_.header.frame_id = cam_name + "_depth";
  cloud_msg_.height       = 480;
  cloud_msg_.width        = 640;
  cloud_msg_.is_dense     = false;
  cloud_msg_.is_bigendian = false;
  cloud_msg_.point_step   = 16;
  cloud_msg_.row_step     = 16 * 640;
  cloud_msg_.fields.resize(4);
  for (auto & f : cloud_msg_.fields) { f.datatype = sensor_msgs::msg::PointField::FLOAT32; f.count = 1; }
  cloud_msg_.fields[0].name = "x";   cloud_msg_.fields[0].offset = 0;
  cloud_msg_.fields[1].name = "y";   cloud_msg_.fields[1].offset = 4;
  cloud_msg_.fields[2].name = "z";   cloud_msg_.fields[2].offset = 8;
  cloud_msg_.fields[3].name = "rgb"; cloud_msg_.fields[3].offset = 12;
  cloud_msg_.data.resize(480 * 640 * 16);

  // ----- freenect init -----
  int ret = freenect_init(&fn_ctx_, NULL);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR INIT");
    rclcpp::shutdown();
    return;
  }

  freenect_set_log_level(fn_ctx_, FREENECT_LOG_WARNING);
  freenect_select_subdevices(fn_ctx_, FREENECT_DEVICE_CAMERA);

  int num_devices = freenect_num_devices(fn_ctx_);
  if (num_devices < 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR GET DEVICES");
    freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
    rclcpp::shutdown();
    return;
  }
  if (num_devices == 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - NO DEVICES FOUND");
    freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
    rclcpp::shutdown();
    return;
  }
  if (device_index_ >= num_devices) {
    RCLCPP_ERROR(
      get_logger(),
      "FREENECT - device_index %d out of range (%d device(s) found)",
      device_index_, num_devices);
    freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
    rclcpp::shutdown();
    return;
  }

  if (!device_serial_.empty()) {
    // Open by serial number — lebih reliable untuk multi-camera setup
    ret = freenect_open_device_by_camera_serial(fn_ctx_, &fn_dev_, device_serial_.c_str());
    if (ret < 0) {
      RCLCPP_ERROR(get_logger(), "FREENECT - ERROR OPENING DEVICE serial='%s'", device_serial_.c_str());
      freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "FREENECT - opening by serial='%s'", device_serial_.c_str());
  } else {
    ret = freenect_open_device(fn_ctx_, &fn_dev_, device_index_);
    if (ret < 0) {
      RCLCPP_ERROR(get_logger(), "FREENECT - ERROR OPENING DEVICE %d", device_index_);
      freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "FREENECT - opening by index=%d", device_index_);
  }

  // Store 'this' so the static callbacks can recover the instance pointer
  freenect_set_user(fn_dev_, this);

  ret = freenect_set_depth_mode(
    fn_dev_,
    freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_MM));
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR SET DEPTH MODE");
    freenect_close_device(fn_dev_); fn_dev_ = nullptr;
    freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
    rclcpp::shutdown();
    return;
  }

  freenect_set_depth_callback(fn_dev_, depth_cb);

  ret = freenect_start_depth(fn_dev_);
  if (ret < 0) {
    RCLCPP_ERROR(get_logger(), "FREENECT - ERROR START DEPTH");
    freenect_close_device(fn_dev_); fn_dev_ = nullptr;
    freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
    rclcpp::shutdown();
    return;
  }

  if (!depth_only_) {
    freenect_set_video_callback(fn_dev_, rgb_cb);
    ret = freenect_start_video(fn_dev_);
    if (ret < 0) {
      RCLCPP_ERROR(get_logger(), "FREENECT - ERROR START VIDEO");
      freenect_stop_depth(fn_dev_);
      freenect_close_device(fn_dev_); fn_dev_ = nullptr;
      freenect_shutdown(fn_ctx_); fn_ctx_ = nullptr;
      rclcpp::shutdown();
      return;
    }
  } else {
    RCLCPP_INFO(get_logger(), "depth_only=true: RGB stream disabled (bandwidth saving mode)");
  }

  timer_ = create_wall_timer(1ms, std::bind(&KinectRosComponent::timer_callback, this));

  if (!device_serial_.empty()) {
    RCLCPP_INFO(
      get_logger(),
      "Kinect serial='%s' opened successfully (%d device(s) found)",
      device_serial_.c_str(), num_devices);
  } else {
    RCLCPP_INFO(
      get_logger(),
      "Kinect device_index=%d opened successfully (%d device(s) found)",
      device_index_, num_devices);
  }
}

KinectRosComponent::~KinectRosComponent()
{
  RCLCPP_INFO(get_logger(), "Stopping Kinect device_index=%d", device_index_);
  if (fn_dev_) {
    freenect_stop_depth(fn_dev_);
    if (!depth_only_) {
      freenect_stop_video(fn_dev_);
    }
    freenect_close_device(fn_dev_);
  }
  if (fn_ctx_) {
    freenect_shutdown(fn_ctx_);
  }
}

/* freenect stores depth data in a static memory region; we wrap it with cv::Mat
   to avoid a copy. The callback only sets a flag – the flag is cleared after publish. */
void KinectRosComponent::depth_cb(freenect_device * dev, void * depth_ptr, uint32_t timestamp)
{
  (void)timestamp;
  auto * self = static_cast<KinectRosComponent *>(freenect_get_user(dev));

  if (self->depth_flag_) {
    return;
  }
  if (self->freenect_depth_pointer_ != static_cast<uint16_t *>(depth_ptr)) {
    self->depth_image_ = cv::Mat(480, 640, CV_16UC1, depth_ptr);
    self->freenect_depth_pointer_ = static_cast<uint16_t *>(depth_ptr);
  }
  self->depth_flag_ = true;
}

void KinectRosComponent::rgb_cb(freenect_device * dev, void * rgb_ptr, uint32_t timestamp)
{
  (void)timestamp;
  auto * self = static_cast<KinectRosComponent *>(freenect_get_user(dev));

  if (self->rgb_flag_) {
    return;
  }
  if (self->freenect_rgb_pointer_ != static_cast<uint8_t *>(rgb_ptr)) {
    self->rgb_image_ = cv::Mat(480, 640, CV_8UC3, rgb_ptr);
    self->freenect_rgb_pointer_ = static_cast<uint8_t *>(rgb_ptr);
  }
  self->rgb_flag_ = true;
}

void KinectRosComponent::timer_callback()
{
  freenect_process_events(fn_ctx_);

  auto stamp = now();
  depth_info_.header.stamp = stamp;

  const bool point_rate_ready = point_publish_rate_ <= 0.0 ||
    last_point_publish_time_.nanoseconds() == 0 ||
    (stamp - last_point_publish_time_).seconds() >= (1.0 / point_publish_rate_);

  // Generate cloud setiap depth fresh tersedia
  // depth_only=true: XYZ saja (warna putih); false: XYZRGB menggunakan rgb terbaru
  if (publish_points_ && depth_flag_ && point_rate_ready &&
    (depth_only_ || freenect_rgb_pointer_ != nullptr))
  {
    constexpr int W = 640, H = 480;

    const double fx = depth_info_.k[0];
    const double fy = depth_info_.k[4];
    const double cx = depth_info_.k[2];
    const double cy = depth_info_.k[5];

    cloud_msg_.header.stamp = stamp;

    // Warna default putih untuk mode depth_only
    static constexpr uint32_t kWhite = 0x00FFFFFFu;
    float white_rgb_f;
    memcpy(&white_rgb_f, &kWhite, 4);

    uint8_t * data_ptr = cloud_msg_.data.data();
    for (int v = 0; v < H; ++v) {
      const uint16_t * depth_row = depth_image_.ptr<uint16_t>(v);
      const cv::Vec3b * rgb_row  = depth_only_ ? nullptr : rgb_image_.ptr<cv::Vec3b>(v);
      for (int u = 0; u < W; ++u) {
        uint8_t * pt = data_ptr + (v * W + u) * 16;
        uint16_t raw = depth_row[u];
        float z = raw * 0.001f;
        if (raw == 0 || z < min_depth_ || z > max_depth_) {
          float nan_val = std::numeric_limits<float>::quiet_NaN();
          float zero = 0.f;
          memcpy(pt + 0,  &nan_val, 4);
          memcpy(pt + 4,  &nan_val, 4);
          memcpy(pt + 8,  &nan_val, 4);
          memcpy(pt + 12, &zero,    4);
          continue;
        }
        float x = static_cast<float>((u - cx) / fx) * z;
        float y = static_cast<float>((v - cy) / fy) * z;
        float rgb_f;
        if (depth_only_) {
          rgb_f = white_rgb_f;
        } else {
          const cv::Vec3b & c = rgb_row[u];
          uint32_t rgb_packed = (static_cast<uint32_t>(c[0]) << 16) |
                                (static_cast<uint32_t>(c[1]) <<  8) |
                                 static_cast<uint32_t>(c[2]);
          memcpy(&rgb_f, &rgb_packed, 4);
        }
        memcpy(pt + 0,  &x,     4);
        memcpy(pt + 4,  &y,     4);
        memcpy(pt + 8,  &z,     4);
        memcpy(pt + 12, &rgb_f, 4);
      }
    }
    // VoxelGrid filter untuk mengurangi jumlah titik
    pcl::PCLPointCloud2::Ptr pcl_in(new pcl::PCLPointCloud2());
    pcl_conversions::toPCL(cloud_msg_, *pcl_in);

    pcl::PCLPointCloud2 pcl_filtered;
    pcl::VoxelGrid<pcl::PCLPointCloud2> voxel;
    voxel.setInputCloud(pcl_in);
    voxel.setLeafSize(
      static_cast<float>(voxel_leaf_size_),
      static_cast<float>(voxel_leaf_size_),
      static_cast<float>(voxel_leaf_size_));
    voxel.filter(pcl_filtered);

    sensor_msgs::msg::PointCloud2 filtered_msg;
    pcl_conversions::fromPCL(pcl_filtered, filtered_msg);
    filtered_msg.header = cloud_msg_.header;

    cloud_pub_->publish(filtered_msg);
    last_point_publish_time_ = stamp;
  }

  if (depth_flag_) {
    if (publish_depth_) {
      auto header = std_msgs::msg::Header();
      header.frame_id = depth_info_.header.frame_id;
      header.stamp    = stamp;
      auto msg = cv_bridge::CvImage(header, "16UC1", depth_image_).toImageMsg();
      depth_pub_.publish(*msg, depth_info_);
    }
    depth_flag_ = false;
  }

  if (!depth_only_ && rgb_flag_) {
    auto header = std_msgs::msg::Header();
    header.frame_id = rgb_info_.header.frame_id;
    header.stamp    = stamp;
    auto msg = cv_bridge::CvImage(header, "rgb8", rgb_image_).toImageMsg();
    rgb_pub_.publish(*msg, rgb_info_);
    rgb_flag_ = false;
  }
}

}  // namespace kinect_ros2

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(kinect_ros2::KinectRosComponent)
