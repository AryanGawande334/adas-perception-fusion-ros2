#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "adas_msgs/msg/object_track.hpp"

using namespace std::chrono_literals;

class QosSensorPubNode : public rclcpp::Node {
public:
  explicit QosSensorPubNode()
  : Node("qos_sensor_pub"), seq_(0U) {
    // High-rate sensors offer BEST_EFFORT, VOLATILE, KEEP_LAST(5)
    publisher_ = this->create_publisher<adas_msgs::msg::ObjectTrack>(
      "/adas/sensor_tracks", rclcpp::SensorDataQoS());

    timer_ = this->create_wall_timer(
      50ms, [this]() { this->publish_sample(); });

    RCLCPP_INFO(
      this->get_logger(),
      "Sensor Publisher started at 20Hz with SensorDataQos (BEST_EFFORT). ");
   }

private:
  void publish_sample() {
    adas_msgs::msg::ObjectTrack msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "base_link";
    msg.track_id = ++seq_;
    msg.classification = adas_msgs::msg::ObjectTrack::CLASS_VEHICLE;
    msg.x = 25.0f;
    msg.y = 0.0f;
    msg.vx = -4.0f;
    msg.vy = 0.0f;
    msg.ttc_sec = 6.25f;

    publisher_->publish(msg);
  }

  rclcpp::Publisher<adas_msgs::msg::ObjectTrack>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint32_t seq_;

};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QosSensorPubNode>());
  rclcpp::shutdown();
  return 0;
}
