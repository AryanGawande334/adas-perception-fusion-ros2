#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "adas_msgs/msg/object_track.hpp"

using namespace std::chrono_literals;

class TrackPublisherNode : public rclcpp::Node {
public:
  explicit TrackPublisherNode()
  : Node("lead_track_publisher"), distance_x_(40.0f) {
    publisher_ = this->create_publisher<adas_msgs::msg::ObjectTrack>(
      "/adas/lead_track", rclcpp::QoS(10));

    timer_ = this->create_wall_timer(
      100ms, [this]() { this->publish_track(); });

    RCLCPP_INFO(this->get_logger(), "Lead Track Publisher started at 10 Hz.");
  }

private:
  void publish_track() {
    constexpr float kRelativeVx = -5.0f;  // Closing at 5.0 m/s
    constexpr float kDtSec = 0.1f;

    adas_msgs::msg::ObjectTrack msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "base_link";
    msg.track_id = 42U;
    msg.classification = adas_msgs::msg::ObjectTrack::CLASS_VEHICLE;
    msg.x = distance_x_;
    msg.y = 0.2f;
    msg.vx = kRelativeVx;
    msg.vy = 0.0f;

    const float closing_speed = -msg.vx;
    msg.ttc_sec = (closing_speed > 0.01f && msg.x > 0.0f)
      ? (msg.x / closing_speed)
      : -1.0f;

    publisher_->publish(msg);

    distance_x_ += kRelativeVx * kDtSec;
    if (distance_x_ < 2.0f) {
      distance_x_ = 40.0f;  // Reset scenario
    }
  }

  rclcpp::Publisher<adas_msgs::msg::ObjectTrack>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  float distance_x_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
