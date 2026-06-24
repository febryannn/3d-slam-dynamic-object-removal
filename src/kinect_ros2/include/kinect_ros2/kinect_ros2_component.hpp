#ifndef KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_
#define KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_

extern "C"
{
  #include "libfreenect.h"
}
#include "rclcpp/rclcpp.hpp"
#include "camera_info_manager/camera_info_manager.hpp"
#include "image_transport/image_transport.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include <opencv2/opencv.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

namespace kinect_ros2
{

class KinectRosComponent : public rclcpp::Node
{
public:
  explicit KinectRosComponent(const rclcpp::NodeOptions & options);
  ~KinectRosComponent();

private:
  // freenect handles
  freenect_context * fn_ctx_;
  freenect_device * fn_dev_;

  // Per-instance image buffers (not static – each camera has its own)
  cv::Mat depth_image_;
  cv::Mat rgb_image_;
  uint16_t * freenect_depth_pointer_;
  uint8_t * freenect_rgb_pointer_;
  bool depth_flag_;
  bool rgb_flag_;

  int device_index_;
  std::string device_serial_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<camera_info_manager::CameraInfoManager> rgb_info_manager_, depth_info_manager_;
  sensor_msgs::msg::CameraInfo rgb_info_, depth_info_;

  image_transport::CameraPublisher depth_pub_, rgb_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  sensor_msgs::msg::PointCloud2 cloud_msg_;  // pre-allocated, reused every frame
  double voxel_leaf_size_;
  double point_publish_rate_;
  rclcpp::Time last_point_publish_time_;
  float min_depth_;      // minimum valid depth (meter) — Kinect v1: 0.5
  float max_depth_;      // maximum valid depth (meter) — Kinect v1: 3.5
  bool depth_only_;      // true = skip RGB stream to save USB bandwidth
  bool publish_depth_;   // false = do not publish depth image/camera_info
  bool publish_points_;  // false = depth image only, skip cloud generation

  // Static callbacks use freenect_get_user(dev) to retrieve the instance pointer
  static void depth_cb(freenect_device * dev, void * depth_ptr, uint32_t timestamp);
  static void rgb_cb(freenect_device * dev, void * rgb_ptr, uint32_t timestamp);

  void timer_callback();
};

}
#endif  // KINECT_ROS2__KINECT_ROS2_COMPONENT_HPP_
