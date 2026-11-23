#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

class SpeedMonitorNode : public rclcpp::Node {
public:
  explicit SpeedMonitorNode()
  : Node("vehicle_speed_monitor") {
    subscription_ = this->create_subscription<std_msgs::msg::Float32>(
      "/vehicle/speed_mps",
      rclcpp::QoS(10),
      [this](const std_msgs::msg::Float32 & msg) {
        this->on_speed_received(msg);
      });

    RCLCPP_INFO(this->get_logger(), "Vehicle Speed Monitor listening on /vehicle/speed_mps.");
  }

private:
  void on_speed_received(const std_msgs::msg::Float32 & msg) const {
    constexpr float kMpsToKmph = 3.6f;
    constexpr float kSpeedLimitKmph = 80.0f;
    const float speed_kmph = msg.data * kMpsToKmph;

    if (speed_kmph > kSpeedLimitKmph) {
      RCLCPP_WARN(
        this->get_logger(),
        "OVERSPEED ALERT: %.2f m/s (%.1f km/h)", msg.data, speed_kmph);
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "Ego speed: %.2f m/s (%.1f km/h)", msg.data, speed_kmph);
    }
  }

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr subscription_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpeedMonitorNode>());
  rclcpp::shutdown();
  return 0;
}