#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "image_transport/image_transport.hpp"
#include "opencv2/imgproc.hpp"

class CannyEdgeNode : public rclcpp::Node {
public:
  explicit CannyEdgeNode()
  : Node("canny_edge_node") {
    low_thresh_ = this->declare_parameter<double>("canny_low", 50.0);
    high_thresh_ = this->declare_parameter<double>("canny_high", 150.0);

    edge_pub_ = image_transport::create_publisher(
      this, "/adas/edges", rmw_qos_profile_sensor_data);

    // Subscrie to "rew" transport using BEST_EFFORT sensor QoS
    image_sub_ = image_transport::create_subscription(
      this,
      "/camera/image_raw",
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
        this->on_image(msg);
      },
      "raw",
      rmw_qos_profile_sensor_data);

    RCLCPP_INFO(this->get_logger(), "Canny Edge Node listening on /camera/image_raw -> /adas/edges");
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      // Zero-copy read-onlly view of the incoming image buffer
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge conversion failed: %s", e.what());
      return;
    }

    cv::Mat gray;
    cv::Mat blurred;
    cv::Mat edges;

    cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blurred, cv::Size(5,5), 1.4);
    cv::Canny(blurred, edges, low_thresh_, high_thresh_);

    // Preserve the exact orginal camera timemstamp & frame_id!
    const auto out_msg = cv_bridge::CvImage(msg->header, "mono8", edges).toImageMsg();
    edge_pub_.publish(out_msg);
  }

  double low_thresh_;
  double high_thresh_;
  image_transport::Publisher edge_pub_;
  image_transport::Subscriber image_sub_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CannyEdgeNode>());
  rclcpp::shutdown();
  return 0;
}
