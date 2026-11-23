#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace std::chrono_literals;

class SpeedPublisherNode : public rclcpp::Node {
public:
  explicit SpeedPublisherNode()
  : Node("vehicle_speed_publisher"), speed_mps_(0.0f) {
    publisher_ = this->create_publisher<std_msgs::msg::Float32>(
      "/vehicle/speed_mps", rclcpp::QoS(10));

    timer_ = this->create_wall_timer(
      50ms, [this]() { this->publish_speed(); });

    RCLCPP_INFO(this->get_logger(), "Vehicle Speed Publisher started at 20 Hz.");
  }

private:
  void publish_speed() {
    std_msgs::msg::Float32 msg;
    msg.data = speed_mps_;
    publisher_->publish(msg);

    // Ramp speed from 0 to 35 m/s (~126 km/h), then loop back
    speed_mps_ += 0.5f;
    if (speed_mps_ > 35.0f) {
      speed_mps_ = 0.0f;
    }
  }

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  float speed_mps_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpeedPublisherNode>());
  rclcpp::shutdown();
  return 0;
}