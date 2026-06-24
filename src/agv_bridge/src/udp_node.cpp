#include "rclcpp/rclcpp.hpp"
#include "agv_msgs/msg/kirim_kecepatan_udp.hpp"
#include "agv_msgs/msg/sensor_data_udp.hpp"
#include "agv_bridge/udp_socket.hpp"
#include <thread>
#include <atomic>
#include <cstring>
#include <cmath>
#include <cstdint>

using namespace std::chrono_literals;

class UdpFullNode : public rclcpp::Node
{
public:
    UdpFullNode() : Node("udp_full_node"), running_(true),
                    last_vx_(0.0), last_vy_(0.0), last_omega_(0.0), last_servo_(0.0),
                    target_vx_(0.0), target_vy_(0.0), target_omega_(0.0),
                    cnt_send_kecepatan_(0)
    {
        this->declare_parameter<std::string>("dest_ip", "169.254.1.15");
        this->declare_parameter<int>("dest_port", 4444);
        this->declare_parameter<std::string>("listen_ip", "0.0.0.0");
        this->declare_parameter<int>("listen_port", 8888);
        this->declare_parameter<int>("send_rate_ms", 10);
        this->declare_parameter<double>("max_linear_cmd", 0.5);
        this->declare_parameter<double>("max_angular_cmd", 1.0);
        this->declare_parameter<int>("sensor_timeout_ms", 500);

        dest_ip_    = this->get_parameter("dest_ip").as_string();
        dest_port_  = this->get_parameter("dest_port").as_int();
        listen_ip_  = this->get_parameter("listen_ip").as_string();
        listen_port_= this->get_parameter("listen_port").as_int();
        int send_rate = this->get_parameter("send_rate_ms").as_int();
        max_linear_cmd_ = static_cast<float>(this->get_parameter("max_linear_cmd").as_double());
        max_angular_cmd_ = static_cast<float>(this->get_parameter("max_angular_cmd").as_double());
        sensor_timeout_ms_ = this->get_parameter("sensor_timeout_ms").as_int();
        if (sensor_timeout_ms_ < 100) {
            sensor_timeout_ms_ = 100;
        }
        last_sensor_rx_ns_.store(this->now().nanoseconds());

        RCLCPP_INFO(this->get_logger(), "UDP Full Node started");
        RCLCPP_INFO(this->get_logger(), "Kirim ke: %s:%d", dest_ip_.c_str(), dest_port_);
        RCLCPP_INFO(this->get_logger(), "Listen di: %s:%d", listen_ip_.c_str(), listen_port_);

        if (!udp_socket_.create()) {
            RCLCPP_ERROR(this->get_logger(), "Gagal membuat UDP socket!");
            rclcpp::shutdown();
            return;
        }

        if (!udp_socket_.bind(listen_ip_, listen_port_)) {
            RCLCPP_ERROR(this->get_logger(), "Gagal bind socket!");
            rclcpp::shutdown();
            return;
        }

        sensor_pub_ = this->create_publisher<agv_msgs::msg::SensorDataUdp>(
            "sensor_data", 10
        );

        velocity_sub_ = this->create_subscription<agv_msgs::msg::KirimKecepatanUdp>(
            "velocity_cmd", 10,
            std::bind(&UdpFullNode::velocityCallback, this, std::placeholders::_1)
        );

        send_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(send_rate),
            std::bind(&UdpFullNode::sendTimerCallback, this)
        );

        receive_thread_ = std::thread(&UdpFullNode::receiveLoop, this);

        RCLCPP_INFO(this->get_logger(), "Node siap! Subscribe: /velocity_cmd, Publish: /sensor_data");
    }

    ~UdpFullNode()
    {
        running_ = false;
        if (receive_thread_.joinable()) {
            receive_thread_.join();
        }
        udp_socket_.close();
    }

private:
    void velocityCallback(const agv_msgs::msg::KirimKecepatanUdp::SharedPtr msg)
    {
        float rx_vx = sanitizeAndClamp(msg->kecepatan_x, max_linear_cmd_);
        float rx_vy = sanitizeAndClamp(msg->kecepatan_y, max_linear_cmd_);
        float rx_omega = sanitizeAndClamp(msg->kecepatan_sudut, max_angular_cmd_);

        if (sensorTimedOut(this->now().nanoseconds()) && isNonZeroCommand(rx_vx, rx_vy, rx_omega)) {
            rx_vx = 0.0f;
            rx_vy = 0.0f;
            rx_omega = 0.0f;
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "Command nonzero diabaikan karena /sensor_data timeout");
        }

        target_vx_    = rx_vx;
        target_vy_    = rx_vy;
        target_omega_ = rx_omega;
        last_servo_   = msg->sudut_servo;

        cnt_send_kecepatan_ = 0;

        RCLCPP_INFO(this->get_logger(), "Terima: vx=%.2f, vy=%.2f, w=%.2f, servo=%.2f",
                    target_vx_, target_vy_, target_omega_, last_servo_);
    }

    void sendTimerCallback()
    {
        if (sensorTimedOut(this->now().nanoseconds())) {
            target_vx_    = 0.0f;
            target_vy_    = 0.0f;
            target_omega_ = 0.0f;
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "SENSOR UDP TIMEOUT! Tidak ada /sensor_data, command dipaksa 0");
        }

        // Timeout 1 detik: set target nol, ramp yang turunkan pelan
        if (cnt_send_kecepatan_ >= 100) {
            target_vx_    = 0.0f;
            target_vy_    = 0.0f;
            target_omega_ = 0.0f;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                "TIMEOUT! Tidak ada perintah 1 detik → target = 0");
        }

        if (cnt_send_kecepatan_ >= 100) cnt_send_kecepatan_ = 100;
        else cnt_send_kecepatan_++;

        // Langsung pakai target — ramp dihandle oleh S-curve di STM32
        last_vx_    = target_vx_;
        last_vy_    = target_vy_;
        last_omega_ = target_omega_;

        // Kirim via UDP
        char buffer[64] = {0};
        buffer[0] = 't';
        buffer[1] = 'e';
        buffer[2] = 'l';

        memcpy(buffer + 3,  &last_vy_,    sizeof(float));
        memcpy(buffer + 7,  &last_vx_,    sizeof(float));
        memcpy(buffer + 11, &last_omega_,  sizeof(float));

        float offset_x = 0.0f, offset_y = 0.0f, offset_w = 0.0f;
        memcpy(buffer + 15, &offset_x,    sizeof(float));
        memcpy(buffer + 19, &offset_y,    sizeof(float));
        memcpy(buffer + 23, &offset_w,    sizeof(float));
        memcpy(buffer + 27, &last_servo_, sizeof(float));

        ssize_t sent = udp_socket_.sendTo(buffer, 64, dest_ip_, dest_port_);

        if (sent < 0) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "Gagal mengirim data!");
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "Kirim: vx=%.2f, vy=%.2f, w=%.2f | timeout_cnt: %d/100",
                            last_vx_, last_vy_, last_omega_, cnt_send_kecepatan_);
    }

    void receiveLoop()
    {
        char buffer[1024];

        while (running_ && rclcpp::ok()) {
            ssize_t received = udp_socket_.receiveFrom(buffer, sizeof(buffer), 100);

            if (received > 0) {
                if (received >= 92 && buffer[0] == 't' && buffer[1] == 'e' && buffer[2] == 'l') {
                    last_sensor_rx_ns_.store(this->now().nanoseconds());

                    auto msg = agv_msgs::msg::SensorDataUdp();

                    memcpy(&msg.posisi_x_buffer,     buffer + 3,  sizeof(float));
                    memcpy(&msg.posisi_y_buffer,     buffer + 7,  sizeof(float));
                    memcpy(&msg.sudut_w_buffer,      buffer + 11, sizeof(float));
                    memcpy(&msg.kecepatan_robotx,    buffer + 15, sizeof(float));
                    memcpy(&msg.kecepatan_roboty,    buffer + 19, sizeof(float));
                    memcpy(&msg.kecepatan_robotw,    buffer + 23, sizeof(float));
                    memcpy(&msg.sudut_servo_act,     buffer + 27, sizeof(float));
                    memcpy(&msg.tombol,              buffer + 31, sizeof(uint8_t));
                    memcpy(&msg.vx_global,           buffer + 32, sizeof(float));
                    memcpy(&msg.vy_global,           buffer + 36, sizeof(float));
                    memcpy(&msg.vw_global,           buffer + 40, sizeof(float));
                    memcpy(&msg.rad_w_buffer_magnet, buffer + 44, sizeof(float));
                    memcpy(&msg.rad_w_buffer_mpu,    buffer + 48, sizeof(float));
                    memcpy(&msg.w_mpu,               buffer + 52, sizeof(float));
                    memcpy(&msg.acceleration_x,      buffer + 56, sizeof(float));
                    memcpy(&msg.acceleration_y,      buffer + 60, sizeof(float));
                    memcpy(&msg.magnet_abs,          buffer + 64, sizeof(float));
                    memcpy(&msg.imu_gx,              buffer + 68, sizeof(float));
                    memcpy(&msg.imu_gy,              buffer + 72, sizeof(float));
                    memcpy(&msg.imu_gz,              buffer + 76, sizeof(float));
                    memcpy(&msg.imu_ax,              buffer + 80, sizeof(float));
                    memcpy(&msg.imu_ay,              buffer + 84, sizeof(float));
                    memcpy(&msg.imu_az,              buffer + 88, sizeof(float));

                    if (received >= 132) {
                        memcpy(&msg.ism_yaw,         buffer + 92,  sizeof(float));
                        memcpy(&msg.ism_pitch,       buffer + 96,  sizeof(float));
                        memcpy(&msg.ism_roll,        buffer + 100, sizeof(float));
                        memcpy(&msg.ism_gx,          buffer + 104, sizeof(float));
                        memcpy(&msg.ism_gy,          buffer + 108, sizeof(float));
                        memcpy(&msg.ism_gz,          buffer + 112, sizeof(float));
                        memcpy(&msg.ism_ax,          buffer + 116, sizeof(float));
                        memcpy(&msg.ism_ay,          buffer + 120, sizeof(float));
                        memcpy(&msg.ism_az,          buffer + 124, sizeof(float));
                        memcpy(&msg.ism_status,         buffer + 128, sizeof(float));
                    }
                    if (received >= 136) {
                        memcpy(&msg.yaw_encoder,      buffer + 132, sizeof(float));
                    }
                    if (received >= 152) {
                        memcpy(&msg.ism_mag_heading,  buffer + 136, sizeof(float));
                        memcpy(&msg.ism_mag_x,        buffer + 140, sizeof(float));
                        memcpy(&msg.ism_mag_y,        buffer + 144, sizeof(float));
                        memcpy(&msg.ism_mag_z,        buffer + 148, sizeof(float));
                    }

                    sensor_pub_->publish(msg);

                    float magnet_degree = msg.rad_w_buffer_magnet * 57.295779513f;
                    while (magnet_degree > 180)  magnet_degree -= 360;
                    while (magnet_degree < -180) magnet_degree += 360;
                    float yaw_encoder_degree = msg.yaw_encoder * 57.295779513f;
                    float ism_mag_heading_degree = msg.ism_mag_heading * 57.295779513f;

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                        "pos_X: %.2f, pos_Y: %.2f, sudut: %.2f, magnet: %.2f°, yaw_enc: %.2f°, ism_mag: %.2f°, btn: %d",
                                        msg.posisi_x_buffer, msg.posisi_y_buffer,
                                        msg.sudut_w_buffer, magnet_degree,
                                        yaw_encoder_degree, ism_mag_heading_degree, msg.tombol);
                } else {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                        "Format data tidak valid! Size: %ld", received);
                }
            }
        }
    }

    float sanitizeAndClamp(float value, float limit) const
    {
        if (!std::isfinite(value)) {
            return 0.0f;
        }
        if (value > limit) {
            return limit;
        }
        if (value < -limit) {
            return -limit;
        }
        return value;
    }

    bool sensorTimedOut(int64_t now_ns) const
    {
        const int64_t last_sensor_ns = last_sensor_rx_ns_.load();
        const int64_t sensor_timeout_ns = static_cast<int64_t>(sensor_timeout_ms_) * 1000000LL;
        return last_sensor_ns > 0 && (now_ns - last_sensor_ns) > sensor_timeout_ns;
    }

    bool isNonZeroCommand(float vx, float vy, float omega) const
    {
        return std::fabs(vx) > 0.001f || std::fabs(vy) > 0.001f || std::fabs(omega) > 0.001f;
    }

    // Member variables
    udp_helper::UdpSocket udp_socket_;
    rclcpp::Publisher<agv_msgs::msg::SensorDataUdp>::SharedPtr sensor_pub_;
    rclcpp::Subscription<agv_msgs::msg::KirimKecepatanUdp>::SharedPtr velocity_sub_;
    rclcpp::TimerBase::SharedPtr send_timer_;
    std::thread receive_thread_;
    std::atomic<bool> running_;

    std::string dest_ip_;
    int dest_port_;
    std::string listen_ip_;
    int listen_port_;

    float last_vx_;
    float last_vy_;
    float last_omega_;
    float last_servo_;
    float target_vx_;
    float target_vy_;
    float target_omega_;
    float max_linear_cmd_;
    float max_angular_cmd_;
    int cnt_send_kecepatan_;
    int sensor_timeout_ms_;
    std::atomic<int64_t> last_sensor_rx_ns_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UdpFullNode>();
    RCLCPP_INFO(node->get_logger(), "UDP Node - dri_ws");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
