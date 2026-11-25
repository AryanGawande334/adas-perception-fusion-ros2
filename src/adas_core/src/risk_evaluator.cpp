#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "adas_msgs/msg/object_track.hpp"
#include "adas_msgs/srv/evaluate_risk.hpp"

class RiskEvaluatorNode : public rclcpp::Node {
public:
  explicit RiskEvaluatorNode()
  : Node("risk_evaluator") {
    // ROS 2 floating-point parameters use double (not float)
    ttc_threshold_sec_ = this->declare_parameter<double>("ttc_threshold_sec", 2.5);

    // Must store this handle as a member, otherwise callback unregisters immediately
    param_callback_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        return this->on_parameters_set(params);
      });

    track_sub_ = this->create_subscription<adas_msgs::msg::ObjectTrack>(
      "/adas/lead_track",
      rclcpp::QoS(10),
      [this](const adas_msgs::msg::ObjectTrack & msg) {
        this->on_track_received(msg);
      });

    risk_srv_ = this->create_service<adas_msgs::srv::EvaluateRisk>(
      "/adas/evaluate_risk",
      [this](
        const std::shared_ptr<adas_msgs::srv::EvaluateRisk::Request> request,
        std::shared_ptr<adas_msgs::srv::EvaluateRisk::Response> response) {
        this->handle_evaluate_risk(request, response);
      });

    RCLCPP_INFO(
      this->get_logger(),
      "Risk Evaluator started (ttc_threshold_sec=%.2f s). Service ready at /adas/evaluate_risk",
      ttc_threshold_sec_);
  }

private:
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "Parameters accepted";

    for (const auto & param : params) {
      if (param.get_name() == "ttc_threshold_sec") {
        if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = "ttc_threshold_sec must be a double";
          break;
        }
        const double candidate = param.as_double();
        if (candidate <= 0.0 || candidate > 10.0) {
          result.successful = false;
          result.reason = "ttc_threshold_sec must be in range (0.0, 10.0] seconds";
          RCLCPP_WARN(
            this->get_logger(),
            "Rejected invalid ttc_threshold_sec=%.2f", candidate);
          break;
        }
        ttc_threshold_sec_ = candidate;
        RCLCPP_INFO(
          this->get_logger(),
          "Updated ttc_threshold_sec to %.2f s", ttc_threshold_sec_);
      }
    }
    return result;
  }

  void on_track_received(const adas_msgs::msg::ObjectTrack & msg) const {
    if (msg.ttc_sec >= 0.0f && static_cast<double>(msg.ttc_sec) <= ttc_threshold_sec_) {
      RCLCPP_WARN(
        this->get_logger(),
        "FCW CRITICAL [Track %u]: x=%.1f m, TTC=%.2f s (threshold=%.2f s)",
        msg.track_id, msg.x, msg.ttc_sec, ttc_threshold_sec_);
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "SAFE [Track %u]: x=%.1f m, TTC=%.2f s (threshold=%.2f s)",
        msg.track_id, msg.x, msg.ttc_sec, ttc_threshold_sec_);
    }
  }

  void handle_evaluate_risk(
    const std::shared_ptr<adas_msgs::srv::EvaluateRisk::Request> request,
    std::shared_ptr<adas_msgs::srv::EvaluateRisk::Response> response) const {
    const auto & track = request->track;
    const float threshold = request->ttc_threshold_sec;

    if (threshold <= 0.0f) {
      response->is_critical = false;
      response->reason = "Invalid threshold: must be greater than 0.0 s";
      return;
    }

    if (track.ttc_sec < 0.0f) {
      response->is_critical = false;
      response->reason = "Target is not closing (TTC invalid/sentinel)";
    } else if (track.ttc_sec <= threshold) {
      response->is_critical = true;
      response->reason = "CRITICAL: TTC is at or below threshold";
    } else {
      response->is_critical = false;
      response->reason = "SAFE: TTC is above threshold";
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Service call processed for Track %u -> critical=%s (%s)",
      track.track_id,
      response->is_critical ? "true" : "false",
      response->reason.c_str());
  }

  double ttc_threshold_sec_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Subscription<adas_msgs::msg::ObjectTrack>::SharedPtr track_sub_;
  rclcpp::Service<adas_msgs::srv::EvaluateRisk>::SharedPtr risk_srv_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RiskEvaluatorNode>());
  rclcpp::shutdown();
  return 0;
}
