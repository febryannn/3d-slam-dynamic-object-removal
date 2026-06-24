#include <iostream>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <memory>
#include <chrono>
#include <iomanip>
#include <thread>
#include <cctype>
#include <rclcpp/rclcpp.hpp>
#include "agv_msgs/msg/kirim_kecepatan_udp.hpp"

using namespace std::chrono_literals;

#define RESET   "\033[0m"
#define RED     "\033[31m"
#define GREEN   "\033[32m"
#define YELLOW  "\033[33m"
#define BLUE    "\033[34m"
#define MAGENTA "\033[35m"
#define CYAN    "\033[36m"
#define BOLD    "\033[1m"
#define CLEAR   "\033[2J\033[1;1H"

class TeleopKeyboard : public rclcpp::Node
{
public:
    TeleopKeyboard() : Node("teleop_keyboard"),
                       velx_(0.0), vely_(0.0), velw_(0.0),
                       servo_angle_(0.0),

                       // Kecepatan default linear diatur menjadi 0.30 m/s
                       speed_linear_(0.30),

                       // Kecepatan rotasi default
                       speed_angular_(0.3),

                       holonomic_mode_(false),
                       auto_publish_mode_(false),
                       last_key_(' ')
    {
        this->declare_parameter<double>("max_linear_speed", 0.5);
        this->declare_parameter<double>("max_angular_speed", 1.0);
        this->declare_parameter<double>("speed_increment", 0.05);
        this->declare_parameter<double>("servo_increment", 5.0);
        this->declare_parameter<bool>("enable_servo", false);

        max_linear_speed_ = this->get_parameter("max_linear_speed").as_double();
        max_angular_speed_ = this->get_parameter("max_angular_speed").as_double();
        speed_increment_   = this->get_parameter("speed_increment").as_double();
        servo_increment_   = this->get_parameter("servo_increment").as_double();
        enable_servo_      = this->get_parameter("enable_servo").as_bool();

        velocity_pub_ = this->create_publisher<agv_msgs::msg::KirimKecepatanUdp>(
            "velocity_cmd", 10
        );

        RCLCPP_INFO(this->get_logger(), "Teleop started");
    }

    void updateVelocity(char key)
    {
        last_key_ = key;
        char lower_key = std::tolower(key);

        switch(lower_key) {
            case 'w':
                velx_ = speed_linear_;
                vely_ = 0.0;
                velw_ = 0.0;
                publishVelocity();
                displayStatus();
                break;

            case 's':
                velx_ = -speed_linear_;
                vely_ = 0.0;
                velw_ = 0.0;
                publishVelocity();
                displayStatus();
                break;

            case 'a':
                if (holonomic_mode_) {
                    velx_ = 0.0;
                    vely_ = speed_linear_;
                    velw_ = 0.0;
                } else {
                    velx_ = 0.0;
                    vely_ = 0.0;
                    velw_ = speed_angular_;
                }
                publishVelocity();
                displayStatus();
                break;

            case 'd':
                if (holonomic_mode_) {
                    velx_ = 0.0;
                    vely_ = -speed_linear_;
                    velw_ = 0.0;
                } else {
                    velx_ = 0.0;
                    vely_ = 0.0;
                    velw_ = -speed_angular_;
                }
                publishVelocity();
                displayStatus();
                break;

            case 'q':
                speed_linear_ += speed_increment_;
                speed_angular_ += speed_increment_;

                if (speed_linear_ > max_linear_speed_) {
                    speed_linear_ = max_linear_speed_;
                }

                if (speed_angular_ > max_angular_speed_) {
                    speed_angular_ = max_angular_speed_;
                }

                displayStatus();
                break;

            case 'e':
                speed_linear_ -= speed_increment_;
                speed_angular_ -= speed_increment_;

                if (speed_linear_ < 0.05) {
                    speed_linear_ = 0.05;
                }

                if (speed_angular_ < 0.1) {
                    speed_angular_ = 0.1;
                }

                displayStatus();
                break;

            case 'i':
                if (enable_servo_) {
                    servo_angle_ += servo_increment_;

                    if (servo_angle_ > 90.0) {
                        servo_angle_ = 90.0;
                    }

                    displayStatus();
                }
                break;

            case 'k':
                if (enable_servo_) {
                    servo_angle_ -= servo_increment_;

                    if (servo_angle_ < -90.0) {
                        servo_angle_ = -90.0;
                    }

                    displayStatus();
                }
                break;

            case 'r':
                velx_ = 0.0;
                vely_ = 0.0;
                velw_ = 0.0;
                servo_angle_ = 0.0;

                // Reset speed linear kembali ke 0.30 m/s
                speed_linear_ = 0.30;
                speed_angular_ = 0.3;

                publishVelocity();
                displayStatus();
                break;

            case 't':
                holonomic_mode_ = !holonomic_mode_;

                velx_ = 0.0;
                vely_ = 0.0;
                velw_ = 0.0;

                publishVelocity();

                RCLCPP_INFO(this->get_logger(), "Holonomic: %s",
                            holonomic_mode_ ? "ON" : "OFF");

                displayStatus();
                break;

            case ' ':
                velx_ = 0.0;
                vely_ = 0.0;
                velw_ = 0.0;

                publishVelocity();

                RCLCPP_WARN(this->get_logger(), "EMERGENCY STOP!");
                displayStatus();
                break;

            case 'z':
                auto_publish_mode_ = !auto_publish_mode_;
                displayStatus();
                break;

            default:
                break;
        }
    }

    void displayStatus()
    {
        std::cout << CLEAR;

        std::cout << BOLD CYAN "╔════════════════════════════════════════════════════════════╗\n" RESET;
        std::cout << BOLD CYAN "║" RESET "          AGV Robot Teleop Keyboard Control                 " BOLD CYAN "║\n" RESET;
        std::cout << BOLD CYAN "╚════════════════════════════════════════════════════════════╝\n" RESET;

        std::cout << "\n";

        if (!auto_publish_mode_) {
            std::cout << BOLD "  MODE: " RESET GREEN "[ 1 ] MANUAL" RESET
                      << " — publish hanya saat tombol ditekan\n";
            std::cout << "        " YELLOW "Tekan Z" RESET " untuk pindah ke Mode Auto\n";
        } else {
            std::cout << BOLD "  MODE: " RESET MAGENTA "[ 2 ] AUTO PUBLISH" RESET
                      << " — publish otomatis setiap 100ms\n";
            std::cout << "        " YELLOW "Tekan Z" RESET " untuk pindah ke Mode Manual\n";
        }

        std::cout << "\n" BOLD GREEN "Controls:\n" RESET;
        std::cout << "   W/S : Maju/Mundur    │  A/D : Rotasi Kiri/Kanan\n";
        std::cout << "   Q/E : Tambah/Kurang speed\n";
        std::cout << "   Z   : Toggle Mode    │  SPACE : Emergency Stop\n";
        std::cout << "   R   : Reset          │  T : Toggle Holonomic\n";

        if (enable_servo_) {
            std::cout << "   I/K : Servo Naik/Turun\n";
        }

        std::cout << "\n" BOLD BLUE "╔═══════════════════ Current Status ═══════════════════╗\n" RESET;

        std::cout << BOLD GREEN "Speed Settings:\n" RESET;
        std::cout << "  Linear  : " YELLOW << std::fixed << std::setprecision(2)
                  << speed_linear_ << " m/s" RESET
                  << "  │  Angular : " YELLOW << speed_angular_ << " rad/s" RESET "\n";

        std::cout << "\n" BOLD CYAN "Current Velocity:\n" RESET;

        std::cout << "  Vx: " << (velx_ >= 0 ? GREEN : RED)
                  << std::setw(6) << velx_ << " m/s" RESET " │ ";

        std::cout << "Vy: " << (vely_ >= 0 ? GREEN : RED)
                  << std::setw(6) << vely_ << " m/s" RESET " │ ";

        std::cout << "ω: "  << (velw_ >= 0 ? GREEN : RED)
                  << std::setw(6) << velw_ << " rad/s" RESET "\n";

        if (enable_servo_) {
            std::cout << "\n" BOLD MAGENTA "Servo: " RESET YELLOW
                      << servo_angle_ << "°" RESET "\n";
        }

        std::cout << "\n" BOLD "Holonomic: " RESET;
        std::cout << (holonomic_mode_ ? GREEN "ON" RESET : CYAN "OFF" RESET) << "\n";

        std::cout << "Last key : " YELLOW "'" << last_key_ << "'" RESET "\n";

        std::cout << BOLD BLUE "╚═══════════════════════════════════════════════════════╝\n" RESET;
        std::cout << std::flush;
    }

    int getch()
    {
        struct termios oldt, newt;
        int ch;

        tcgetattr(STDIN_FILENO, &oldt);

        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO);

        tcsetattr(STDIN_FILENO, TCSANOW, &newt);

        ch = getchar();

        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);

        return ch;
    }

private:
    void publishVelocity()
    {
        auto msg = agv_msgs::msg::KirimKecepatanUdp();

        msg.kecepatan_x     = static_cast<float>(velx_);
        msg.kecepatan_y     = static_cast<float>(vely_);
        msg.kecepatan_sudut = static_cast<float>(velw_);
        msg.sudut_servo     = static_cast<float>(servo_angle_);

        velocity_pub_->publish(msg);
    }

    rclcpp::Publisher<agv_msgs::msg::KirimKecepatanUdp>::SharedPtr velocity_pub_;

    double velx_;
    double vely_;
    double velw_;

    double servo_angle_;

    double speed_linear_;
    double speed_angular_;

    double max_linear_speed_;
    double max_angular_speed_;
    double speed_increment_;
    double servo_increment_;

    bool enable_servo_;
    bool holonomic_mode_;
    bool auto_publish_mode_;

    char last_key_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<TeleopKeyboard>();

    node->displayStatus();

    while (rclcpp::ok()) {
        int ch = node->getch();

        if (ch > 0 && ch < 128) {
            node->updateVelocity(static_cast<char>(ch));
        }

        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();

    return 0;
}
