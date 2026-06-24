// wheel_odom_node: SensorDataUdp (dari STM32) -> nav_msgs/Odometry di /odom_wheel.
//
// Dipakai sebagai input EKF eksternal (robot_localization) untuk fuse dengan
// odometry FAST-LIO. FAST-LIO sendiri tetap IMU-only (tidak di-modifikasi).
// EKF hanya memanfaatkan TWIST (vx, vy, vyaw) dari node ini — pose absolut
// dari STM rawan drift karena slip roda, jadi dipublish tapi covariancenya
// dibuat longgar supaya EKF cenderung memakai pose FAST-LIO.

#include "rclcpp/rclcpp.hpp"
#include "agv_msgs/msg/sensor_data_udp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include <cmath>
#include <memory>

class WheelOdomNode : public rclcpp::Node
{
public:
  WheelOdomNode() : Node("wheel_odom_node")
  {
    this->declare_parameter<std::string>("odom_frame", "odom");
    this->declare_parameter<std::string>("base_frame", "base_link");
    this->declare_parameter<std::string>("topic", "/odom_wheel");
    this->declare_parameter<bool>("publish_tf", true);

    // Pose absolut STM dianggap longgar (slip roda → drift), EKF harus lebih
    // percaya FAST-LIO untuk pose. Twist dibuat ketat karena kecepatan roda
    // akurat dalam jangka pendek.
    this->declare_parameter<double>("pose_xy_stddev", 0.10);     // meter
    this->declare_parameter<double>("pose_yaw_stddev_deg", 5.0); // degree
    this->declare_parameter<double>("twist_xy_stddev", 0.05);    // m/s
    this->declare_parameter<double>("twist_yaw_stddev", 0.05);   // rad/s

    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();
    const std::string topic = this->get_parameter("topic").as_string();

    const double pxy  = this->get_parameter("pose_xy_stddev").as_double();
    const double pyaw = this->get_parameter("pose_yaw_stddev_deg").as_double() * M_PI / 180.0;
    const double txy  = this->get_parameter("twist_xy_stddev").as_double();
    const double tyaw = this->get_parameter("twist_yaw_stddev").as_double();
    pose_xy_var_  = pxy * pxy;
    pose_yaw_var_ = pyaw * pyaw;
    twist_xy_var_  = txy * txy;
    twist_yaw_var_ = tyaw * tyaw;

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(topic, 50);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    sensor_sub_ = this->create_subscription<agv_msgs::msg::SensorDataUdp>(
      "/sensor_data", 50,
      std::bind(&WheelOdomNode::sensorCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "Wheel odom started: /sensor_data -> %s  (%s -> %s, yaw: sudut_w_buffer, publish_tf: %s)",
      topic.c_str(), odom_frame_.c_str(), base_frame_.c_str(),
      publish_tf_ ? "true" : "false");
  }

private:
  void sensorCallback(const agv_msgs::msg::SensorDataUdp::SharedPtr msg)
  {
    nav_msgs::msg::Odometry out;
    out.header.stamp = this->get_clock()->now();
    out.header.frame_id = odom_frame_;
    out.child_frame_id  = base_frame_;

    // 1. Ambil nilai mentah dari STM32
    double current_x = static_cast<double>(msg->posisi_x_buffer);
    double current_y = static_cast<double>(msg->posisi_y_buffer);
    double current_yaw = static_cast<double>(msg->sudut_w_buffer) * M_PI / 180.0; // Konversi ke Radian

    // 2. Simpan nilai pertama sebagai titik nol (offset)
    if (first_msg_) {
      init_x_ = current_x;
      init_y_ = current_y;
      init_yaw_ = current_yaw;
      first_msg_ = false;
      RCLCPP_INFO(this->get_logger(), "Odometry direset ke (0,0,0). Offset awal STM32 -> X: %.2f, Y: %.2f, Yaw: %.2f rad", init_x_, init_y_, init_yaw_);
    }

    // 3. Kurangi nilai saat ini dengan nilai inisial
    double dx = current_x - init_x_;
    double dy = current_y - init_y_;

    // 4. Rotasikan frame agar arah hadap robot saat pertama dinyalakan selalu menjadi sumbu X (0 derajat)
    out.pose.pose.position.x = dx * std::cos(-init_yaw_) - dy * std::sin(-init_yaw_);
    out.pose.pose.position.y = dx * std::sin(-init_yaw_) + dy * std::cos(-init_yaw_);
    out.pose.pose.position.z = 0.0;

    // 5. Kalkulasi quaternion orientasi dengan yaw yang sudah di-offset
    const double yaw_terkoreksi = current_yaw - init_yaw_;
    const double h = 0.5 * yaw_terkoreksi;
    out.pose.pose.orientation.x = 0.0;
    out.pose.pose.orientation.y = 0.0;
    out.pose.pose.orientation.z = std::sin(h);
    out.pose.pose.orientation.w = std::cos(h);

    // Twist di body frame (child_frame_id = base_link)
    out.twist.twist.linear.x  = static_cast<double>(msg->kecepatan_robotx);
    out.twist.twist.linear.y  = static_cast<double>(msg->kecepatan_roboty);
    out.twist.twist.linear.z  = 0.0;
    out.twist.twist.angular.x = 0.0;
    out.twist.twist.angular.y = 0.0;
    out.twist.twist.angular.z = static_cast<double>(msg->kecepatan_robotw);

    // Covariance — diagonal. Dimensi unobservable (z, roll, pitch) diberi nilai
    // sangat besar supaya EKF mengabaikannya.
    constexpr double HUGE_ = 1e6;
    for (int i = 0; i < 36; ++i) {
      out.pose.covariance[i]  = 0.0;
      out.twist.covariance[i] = 0.0;
    }
    out.pose.covariance[0]  = pose_xy_var_;  // x
    out.pose.covariance[7]  = pose_xy_var_;  // y
    out.pose.covariance[14] = HUGE_;         // z
    out.pose.covariance[21] = HUGE_;         // roll
    out.pose.covariance[28] = HUGE_;         // pitch
    out.pose.covariance[35] = pose_yaw_var_; // yaw

    out.twist.covariance[0]  = twist_xy_var_;
    out.twist.covariance[7]  = twist_xy_var_;
    out.twist.covariance[14] = HUGE_;
    out.twist.covariance[21] = HUGE_;
    out.twist.covariance[28] = HUGE_;
    out.twist.covariance[35] = twist_yaw_var_;

    odom_pub_->publish(out);

    if (publish_tf_ && tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = out.header;
      tf.child_frame_id = out.child_frame_id;
      tf.transform.translation.x = out.pose.pose.position.x;
      tf.transform.translation.y = out.pose.pose.position.y;
      tf.transform.translation.z = out.pose.pose.position.z;
      tf.transform.rotation = out.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_;
  double pose_xy_var_;
  double pose_yaw_var_;
  double twist_xy_var_;
  double twist_yaw_var_;

  // Variabel tambahan untuk fitur Auto-Reset
  bool first_msg_{true};
  double init_x_{0.0};
  double init_y_{0.0};
  double init_yaw_{0.0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<agv_msgs::msg::SensorDataUdp>::SharedPtr sensor_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelOdomNode>());
  rclcpp::shutdown();
  return 0;
}