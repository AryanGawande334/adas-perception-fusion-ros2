#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "adas_msgs/msg/object_track.hpp"

class QosSensorSubNode : public rclcpp::Node {
public:
  explicit QosSensorSubNode()
  : Node("qos_sensor_sub") {
    const bool use_sensor_qos = this->declare_parameter<bool>("use_sensor_qos", false);

    // Default rclcpp::QoS(10) uses RELIABLE; SensorDataQoS() uses BEST_EFFORT
    const rclcpp::QoS qos_profile =
      use_sensor_qos ? rclcpp::SensorDataQoS() : rclcpp::QoS(10);

    // Production ADAS habit: catch QoS mismatches loudly via event callbacks
    rclcpp::SubscriptionOptions sub_options;
    sub_options.event_callbacks.incompatible_qos_callback =
      [this](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
        RCLCPP_ERROR(
          this->get_logger(),
          "QOS MISMATCH DETECTED! Total incompatible offers: %d (policy kind enum=%d). "
          "Zero messages will arrive until QoS matches!",
          info.total_count,
          static_cast<int>(info.last_policy_kind));
      };

    subscription_ = this->create_subscription<adas_msgs::msg::ObjectTrack>(
      "/adas/sensor_tracks",
      qos_profile,
      [this](const adas_msgs::msg::ObjectTrack & msg) {
        RCLCPP_INFO(
          this->get_logger(),
          "Received Sensor Track #%u (x=%.1f m, TTC=%.2f s)",
          msg.track_id, msg.x, msg.ttc_sec);
      },
      sub_options);

    RCLCPP_INFO(
      this->get_logger(),
      "Sensor Subscriber started with %s QoS.",
      use_sensor_qos ? "SensorDataQoS (BEST_EFFORT)" : "Default (RELIABLE)");
  }

private:
  rclcpp::Subscription<adas_msgs::msg::ObjectTrack>::SharedPtr subscription_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QosSensorSubNode>());
  rclcpp::shutdown();
  return 0;
}
