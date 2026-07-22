#pragma once

#include "hik_camera/ptp_action_preview.hpp"

#include <camera_info_manager/camera_info_manager.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <hik_camera_msg/msg/burst_statistics.hpp>
#include <hik_camera_msg/msg/camera_status.hpp>
#include <hik_camera_msg/msg/camera_statistics.hpp>
#include <hik_camera_msg/msg/frame_metadata.hpp>
#include <hik_camera_msg/srv/reset_statistics.hpp>
#include <hik_camera_msg/srv/start_recording.hpp>
#include <hik_camera_msg/srv/stop_capture.hpp>
#include <hik_camera_msg/srv/stop_recording.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hik_camera
{

class RosBridge : public std::enable_shared_from_this<RosBridge>
{
public:
  explicit RosBridge(const rclcpp::Node::SharedPtr & node);
  ~RosBridge();

  PtpConfig load_config_from_params() const;
  RosHooks & make_hooks();

  void bind_session(AcquisitionSession session);

  void handle_stop_capture(
    const std::shared_ptr<rmw_request_id_t>/*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StopCapture::Request>/*request*/,
    std::shared_ptr<hik_camera_msg::srv::StopCapture::Response> response);

  void handle_start_recording(
    const std::shared_ptr<rmw_request_id_t>/*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StartRecording::Request> request,
    std::shared_ptr<hik_camera_msg::srv::StartRecording::Response> response);

  void handle_stop_recording(
    const std::shared_ptr<rmw_request_id_t>/*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StopRecording::Request>/*request*/,
    std::shared_ptr<hik_camera_msg::srv::StopRecording::Response> response);

  void handle_reset_statistics(
    const std::shared_ptr<rmw_request_id_t>/*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Request>/*request*/,
    std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Response> response);

private:
  void on_main_loop_tick(const MainLoopSnapshot & snap);
  void on_burst(const BurstEvent & ev);
  void publish_statistics(
    const MainLoopSnapshot & snap,
    const std::vector<double> & spread_ok,
    const std::vector<double> & burst_ms);
  void publish_burst(CapturedBurst burst, std::vector<Camera> & cams, int opened);
  void start_publish_worker();
  void stop_publish_worker();
  void setup_diagnostics();
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);

  rclcpp::Node::SharedPtr node_;
  RosHooks hooks_;
  AcquisitionSession session_;
  std::mutex session_mtx_;
  std::thread publish_worker_;

  rclcpp::Publisher<hik_camera_msg::msg::CameraStatistics>::SharedPtr stats_pub_;
  rclcpp::Publisher<hik_camera_msg::msg::BurstStatistics>::SharedPtr burst_pub_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> image_pubs_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr> info_pubs_;
  std::vector<rclcpp::Publisher<hik_camera_msg::msg::FrameMetadata>::SharedPtr> metadata_pubs_;
  std::vector<uint64_t> last_published_frame_counts_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  std::vector<sensor_msgs::msg::CameraInfo> camera_infos_;
  std::vector<bool> camera_calibrated_;

  rclcpp::Service<hik_camera_msg::srv::StopCapture>::SharedPtr stop_capture_srv_;
  rclcpp::Service<hik_camera_msg::srv::StartRecording>::SharedPtr start_recording_srv_;
  rclcpp::Service<hik_camera_msg::srv::StopRecording>::SharedPtr stop_recording_srv_;
  rclcpp::Service<hik_camera_msg::srv::ResetStatistics>::SharedPtr reset_stats_srv_;

  std::unique_ptr<diagnostic_updater::Updater> diag_updater_;
  bool latency_statistics_enable_ = true;
  bool calibration_loaded_ = false;
  double last_stats_publish_sec_ = 0;
  std::atomic<uint64_t> published_image_count_{0};
  uint64_t last_diagnostic_publish_count_ = 0;
  double last_diagnostic_publish_time_ = 0.0;
  double image_publish_rate_ = 0.0;
  int64_t monotonic_to_ros_time_offset_ns_ = 0;
  std::string camera_frame_id_;
  std::string camera_calibration_url_;
  std::string image_encoding_;
  std::vector<std::string> camera_names_;
  std::vector<std::string> camera_frame_ids_;
  std::vector<std::string> camera_calibration_urls_;
  std::string save_directory_;
};

}  // namespace hik_camera
