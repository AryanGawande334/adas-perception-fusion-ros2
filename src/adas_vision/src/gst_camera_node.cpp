#include <atomic>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "image_transport/image_transport.hpp"
#include "opencv2/core.hpp"

class GstCameraNode : public rclcpp::Node {
public:
  explicit GstCameraNode()
  : Node("gst_camera_node"), running_(false), pipeline_(nullptr), appsink_(nullptr) {
    const char * home = std::getenv("HOME");
    const std::string default_path =
      (home ? std::string(home) : std::string("/home/aryan")) + "/adas_ws/data/dashcam.mp4";

    const std::string video_path = this->declare_parameter<std::string>("video_path", default_path);
    const int width = this->declare_parameter<int>("width", 640);
    const int height = this->declare_parameter<int>("height", 360);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_link");

    pub_ = image_transport::create_publisher(
      this, "/camera/image_raw", rmw_qos_profile_sensor_data);

    // Output BGR directly so OpenCV/cv_bridge subscribers avoid R<->B conversion copies
    const std::string pipeline_str =
      "filesrc location=\"" + video_path + "\" ! "
      "decodebin ! videoscale ! videoconvert ! "
      "video/x-raw,format=BGR,width=" + std::to_string(width) +
      ",height=" + std::to_string(height) + " ! "
      "appsink name=ros_sink emit-signals=false sync=true max-buffers=1 drop=true";

    RCLCPP_INFO(this->get_logger(), "Launching GStreamer pipeline:\n  %s", pipeline_str.c_str());

    GError * err = nullptr;
    pipeline_ = gst_parse_launch(pipeline_str.c_str(), &err);
    if (!pipeline_ || err != nullptr) {
      const std::string msg = err ? err->message : "Unknown gst_parse_launch error";
      if (err) {
        g_error_free(err);
      }
      throw std::runtime_error("Failed to create GStreamer pipeline: " + msg);
    }

    appsink_ = gst_bin_get_by_name(GST_BIN(pipeline_), "ros_sink");
    if (!appsink_) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
      throw std::runtime_error("Failed to locate appsink element 'ros_sink'");
    }

    const GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
      cleanup_pipeline();
      throw std::runtime_error("Failed to set GStreamer pipeline to PLAYING");
    }

    running_.store(true);
    capture_thread_ = std::thread([this]() { this->capture_loop(); });
  }

  ~GstCameraNode() override {
    running_.store(false);
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    cleanup_pipeline();
  }

private:
  void capture_loop() {
    while (running_.load() && rclcpp::ok()) {
      // 100 ms timeout lets the loop check running_ / rclcpp::ok() cleanly on Ctrl+C
      GstSample * sample = gst_app_sink_try_pull_sample(
        GST_APP_SINK(appsink_), 100 * GST_MSECOND);

      if (!sample) {
        if (gst_app_sink_is_eos(GST_APP_SINK(appsink_))) {
          RCLCPP_INFO(this->get_logger(), "End of video reached; looping back to start.");
          gst_element_seek_simple(
            pipeline_,
            GST_FORMAT_TIME,
            static_cast<GstSeekFlags>(GST_SEEK_FLAG_FLUSH | GST_SEEK_FLAG_KEY_UNIT),
            0);
        }
        continue;
      }

      GstCaps * caps = gst_sample_get_caps(sample);
      GstBuffer * buffer = gst_sample_get_buffer(sample);
      if (!caps || !buffer) {
        gst_sample_unref(sample);
        continue;
      }

      int width = 0;
      int height = 0;
      GstStructure * s = gst_caps_get_structure(caps, 0);
      gst_structure_get_int(s, "width", &width);
      gst_structure_get_int(s, "height", &height);

      GstMapInfo map;
      if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
        // Non-owning cv::Mat view directly over GStreamer's mapped pixel buffer
        const size_t stride = static_cast<size_t>(GST_ROUND_UP_4(width * 3));
        cv::Mat frame(height, width, CV_8UC3, map.data, stride);

        std_msgs::msg::Header header;
        header.stamp = this->get_clock()->now();
        header.frame_id = frame_id_;

        const auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
        pub_.publish(msg);

        gst_buffer_unmap(buffer, &map);
      }

      gst_sample_unref(sample);
    }
  }

  void cleanup_pipeline() {
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
    }
    if (appsink_) {
      gst_object_unref(appsink_);
      appsink_ = nullptr;
    }
    if (pipeline_) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
  }

  std::string frame_id_;
  image_transport::Publisher pub_;
  std::atomic<bool> running_;
  std::thread capture_thread_;
  GstElement * pipeline_;
  GstElement * appsink_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  gst_init(nullptr, nullptr);

  {
    auto node = std::make_shared<GstCameraNode>();
    rclcpp::spin(node);
  }

  rclcpp::shutdown();
  return 0;
}
