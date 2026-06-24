#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"

#include <sys/statvfs.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
using KeyValue = diagnostic_msgs::msg::KeyValue;

class SystemMetricsNode : public rclcpp::Node
{
public:
  SystemMetricsNode()
  : Node("system_metrics_node")
  {
    declare_parameter<std::string>("network_interface", "");
    declare_parameter<std::string>("disk_path", "/");
    declare_parameter<double>("publish_rate", 1.0);

    network_interface_ = get_parameter("network_interface").as_string();
    disk_path_ = get_parameter("disk_path").as_string();
    double publish_rate = get_parameter("publish_rate").as_double();
    if (publish_rate <= 0.0) {
      publish_rate = 1.0;
    }

    pub_ = create_publisher<DiagnosticArray>("/raspi/system_metrics", rclcpp::QoS(10));
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&SystemMetricsNode::timerCallback, this));

    RCLCPP_INFO(
      get_logger(), "System metrics started: /raspi/system_metrics rate=%.2f Hz interface='%s'",
      publish_rate, network_interface_.c_str());
  }

private:
  struct CpuTimes
  {
    uint64_t user = 0;
    uint64_t nice = 0;
    uint64_t system = 0;
    uint64_t idle = 0;
    uint64_t iowait = 0;
    uint64_t irq = 0;
    uint64_t softirq = 0;
    uint64_t steal = 0;

    uint64_t idleAll() const { return idle + iowait; }

    uint64_t total() const
    {
      return user + nice + system + idle + iowait + irq + softirq + steal;
    }
  };

  struct NetStats
  {
    bool valid = false;
    std::string interface_name;
    uint64_t rx_bytes = 0;
    uint64_t tx_bytes = 0;
  };

  void addKey(std::vector<KeyValue> & values, const std::string & key, const std::string & value) const
  {
    KeyValue kv;
    kv.key = key;
    kv.value = value;
    values.push_back(kv);
  }

  void addKey(std::vector<KeyValue> & values, const std::string & key, double value) const
  {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(3) << value;
    addKey(values, key, ss.str());
  }

  void addKey(std::vector<KeyValue> & values, const std::string & key, uint64_t value) const
  {
    addKey(values, key, std::to_string(value));
  }

  bool readCpu(CpuTimes & out) const
  {
    std::ifstream f("/proc/stat");
    std::string cpu;
    if (!(f >> cpu) || cpu != "cpu") {
      return false;
    }
    f >> out.user >> out.nice >> out.system >> out.idle >> out.iowait
      >> out.irq >> out.softirq >> out.steal;
    return true;
  }

  double cpuPercent()
  {
    CpuTimes current;
    if (!readCpu(current)) {
      return -1.0;
    }
    if (!have_prev_cpu_) {
      prev_cpu_ = current;
      have_prev_cpu_ = true;
      return 0.0;
    }

    const uint64_t total_delta = current.total() - prev_cpu_.total();
    const uint64_t idle_delta = current.idleAll() - prev_cpu_.idleAll();
    prev_cpu_ = current;
    if (total_delta == 0) {
      return 0.0;
    }
    return 100.0 * static_cast<double>(total_delta - idle_delta) /
      static_cast<double>(total_delta);
  }

  bool readMem(double & used_percent, uint64_t & total_kb, uint64_t & available_kb) const
  {
    std::ifstream f("/proc/meminfo");
    std::string key;
    uint64_t value = 0;
    std::string unit;
    total_kb = 0;
    available_kb = 0;

    while (f >> key >> value >> unit) {
      if (key == "MemTotal:") {
        total_kb = value;
      } else if (key == "MemAvailable:") {
        available_kb = value;
      }
    }
    if (total_kb == 0) {
      return false;
    }
    used_percent = 100.0 * static_cast<double>(total_kb - available_kb) /
      static_cast<double>(total_kb);
    return true;
  }

  bool readDisk(double & used_percent, uint64_t & free_bytes) const
  {
    struct statvfs st;
    if (statvfs(disk_path_.c_str(), &st) != 0) {
      return false;
    }
    const uint64_t total = static_cast<uint64_t>(st.f_blocks) * st.f_frsize;
    const uint64_t available = static_cast<uint64_t>(st.f_bavail) * st.f_frsize;
    free_bytes = available;
    if (total == 0) {
      return false;
    }
    used_percent = 100.0 * static_cast<double>(total - available) /
      static_cast<double>(total);
    return true;
  }

  NetStats readNet() const
  {
    std::ifstream f("/proc/net/dev");
    std::string line;
    NetStats best;

    while (std::getline(f, line)) {
      const auto colon = line.find(':');
      if (colon == std::string::npos) {
        continue;
      }

      std::string iface = line.substr(0, colon);
      iface.erase(0, iface.find_first_not_of(" \t"));
      iface.erase(iface.find_last_not_of(" \t") + 1);
      if (iface == "lo") {
        continue;
      }
      if (!network_interface_.empty() && iface != network_interface_) {
        continue;
      }

      std::istringstream ss(line.substr(colon + 1));
      uint64_t rx_bytes = 0;
      uint64_t skip = 0;
      uint64_t tx_bytes = 0;
      ss >> rx_bytes;
      for (int i = 0; i < 7; ++i) {
        ss >> skip;
      }
      ss >> tx_bytes;
      if (!ss.fail()) {
        best.valid = true;
        best.interface_name = iface;
        best.rx_bytes = rx_bytes;
        best.tx_bytes = tx_bytes;
        return best;
      }
    }

    return best;
  }

  void timerCallback()
  {
    DiagnosticArray array;
    array.header.stamp = now();

    DiagnosticStatus status;
    status.name = "system_metrics";
    status.hardware_id = "host";
    status.level = DiagnosticStatus::OK;
    status.message = "ok";

    const double cpu = cpuPercent();
    addKey(status.values, "cpu_percent", cpu);

    double load[3] = {-1.0, -1.0, -1.0};
    if (getloadavg(load, 3) == 3) {
      addKey(status.values, "load_1m", load[0]);
      addKey(status.values, "load_5m", load[1]);
      addKey(status.values, "load_15m", load[2]);
    }

    double mem_used = -1.0;
    uint64_t mem_total_kb = 0;
    uint64_t mem_available_kb = 0;
    if (readMem(mem_used, mem_total_kb, mem_available_kb)) {
      addKey(status.values, "mem_used_percent", mem_used);
      addKey(status.values, "mem_total_kb", mem_total_kb);
      addKey(status.values, "mem_available_kb", mem_available_kb);
    } else {
      status.level = DiagnosticStatus::WARN;
      addKey(status.values, "mem_error", std::string("unavailable"));
    }

    double disk_used = -1.0;
    uint64_t disk_free_bytes = 0;
    if (readDisk(disk_used, disk_free_bytes)) {
      addKey(status.values, "disk_path", disk_path_);
      addKey(status.values, "disk_used_percent", disk_used);
      addKey(status.values, "disk_free_bytes", disk_free_bytes);
    } else {
      status.level = DiagnosticStatus::WARN;
      addKey(status.values, "disk_error", std::string("unavailable"));
    }

    const NetStats net = readNet();
    if (net.valid) {
      addKey(status.values, "network_interface", net.interface_name);
      addKey(status.values, "network_rx_bytes", net.rx_bytes);
      addKey(status.values, "network_tx_bytes", net.tx_bytes);
    } else {
      status.level = DiagnosticStatus::WARN;
      addKey(status.values, "network_error", std::string("unavailable"));
    }

    array.status.push_back(status);
    pub_->publish(array);
  }

  std::string network_interface_;
  std::string disk_path_;
  CpuTimes prev_cpu_;
  bool have_prev_cpu_ = false;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SystemMetricsNode>());
  rclcpp::shutdown();
  return 0;
}
