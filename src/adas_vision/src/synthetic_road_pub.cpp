#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "image_transport/image_transport.hpp"
#include "opencv2/imgproc.hpp"

using namespace std::chrono_literals;

class SyntheticRoadPubNode : public rclcpp::Node {
public:
  explicit SyntheticRoadPubNode()
  : Node ("synthetic_road_pub"), frame_idx_(0) {
    // BEST_EFFORT sensor QoS (same principle as Day 5)
    pub_ = image_transport::create_publisher(
      this, "/camera/image_raw", rmw_qos_profile_sensor_data);

    // 30 FPS (33 ms period)
    timer_ = this->create_wall_timer(
      33ms, [this]() { this->publish_frame(); });

    RCLCPP_INFO(this->get_logger(), "Sythetic Road Camera startedat ~30FPS on /camera/image_raw");

  }

private:
  void publish_frame() {
    // 640x480 dark gray asphalt background (BGR format)
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(45, 45, 45));

    // Left & right perspective lane markings
    cv::line(frame, cv::Point(120, 480), cv::Point(270, 220), cv::Scalar(255, 255, 255), 5);
    cv::line(frame, cv::Point(520, 480), cv::Point(370, 220), cv::Scalar(0, 220, 255), 5);

    // Moving lead vehicle box sweeping across the lane
    const int car_x = 260 + ((frame_idx_ * 2) % 80) - 40;
    cv::rectangle(frame, cv::Point(car_x, 260), cv::Point(car_x + 90, 330), cv::Scalar(40, 60, 220), -1);
    cv::rectangle(frame, cv::Point(car_x, 260), cv::Point(car_x + 90, 330), cv::Scalar(255, 255, 255), 2);

    std_msgs::msg::Header header;
    header.stamp = this->get_clock()->now();
    header.frame_id = "camera_link";

    // Convert cv::Mat -> sensor_msgs/Image and publish
    const auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
    pub_.publish(msg);
    ++frame_idx_;
  }

  image_transport::Publisher pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int frame_idx_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SyntheticRoadPubNode>());
  rclcpp::shutdown();
  return 0;
}
