#include "rclcpp/rclcpp.hpp"
#include "agv_msgs/msg/sensor_data_udp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuBridgeNode : public rclcpp::Node
{
public:
  ImuBridgeNode() : Node("imu_bridge_node")
  {
    this->declare_parameter<std::string>("imu_frame_id", "imu_link");
    this->declare_parameter<std::string>("imu_source", "imu");
    imu_frame_id_ = this->get_parameter("imu_frame_id").as_string();
    imu_source_ = this->get_parameter("imu_source").as_string();

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
    sensor_sub_ = this->create_subscription<agv_msgs::msg::SensorDataUdp>(
      "/sensor_data", 10,
      std::bind(&ImuBridgeNode::sensorCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "IMU Bridge started: /sensor_data -> /imu/data (frame: %s, source: %s)",
      imu_frame_id_.c_str(), imu_source_.c_str());
  }

private:
  void sensorCallback(const agv_msgs::msg::SensorDataUdp::SharedPtr msg)
  {
    auto imu_msg = sensor_msgs::msg::Imu();
    imu_msg.header.stamp    = this->get_clock()->now();
    imu_msg.header.frame_id = imu_frame_id_;

    if (imu_source_ == "ism") {
      imu_msg.angular_velocity.x = static_cast<double>(msg->ism_gx);
      imu_msg.angular_velocity.y = static_cast<double>(msg->ism_gy);
      imu_msg.angular_velocity.z = static_cast<double>(msg->ism_gz);
      imu_msg.linear_acceleration.x = static_cast<double>(msg->ism_ax);
      imu_msg.linear_acceleration.y = static_cast<double>(msg->ism_ay);
      imu_msg.linear_acceleration.z = static_cast<double>(msg->ism_az);
    } else {
      imu_msg.angular_velocity.x = static_cast<double>(msg->imu_gx);
      imu_msg.angular_velocity.y = static_cast<double>(msg->imu_gy);
      imu_msg.angular_velocity.z = static_cast<double>(msg->imu_gz);
      imu_msg.linear_acceleration.x = static_cast<double>(msg->imu_ax);
      imu_msg.linear_acceleration.y = static_cast<double>(msg->imu_ay);
      imu_msg.linear_acceleration.z = static_cast<double>(msg->imu_az);
    }

    // REP-145: orientation_covariance[0] = -1 means orientation not provided.
    imu_msg.orientation_covariance[0] = -1.0;

    imu_msg.angular_velocity_covariance[0] = 0.1;
    imu_msg.angular_velocity_covariance[4] = 0.1;
    imu_msg.angular_velocity_covariance[8] = 0.1;
    imu_msg.linear_acceleration_covariance[0] = 0.1;
    imu_msg.linear_acceleration_covariance[4] = 0.1;
    imu_msg.linear_acceleration_covariance[8] = 0.1;

    imu_pub_->publish(imu_msg);
  }

  std::string imu_frame_id_;
  std::string imu_source_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<agv_msgs::msg::SensorDataUdp>::SharedPtr sensor_sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
