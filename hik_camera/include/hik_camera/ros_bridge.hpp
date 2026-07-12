#pragma once

#include "hik_camera/ptp_action_preview.hpp"

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <hik_camera_msg/msg/burst_statistics.hpp>
#include <hik_camera_msg/msg/camera_statistics.hpp>
#include <hik_camera_msg/srv/reset_statistics.hpp>
#include <hik_camera_msg/srv/start_recording.hpp>
#include <hik_camera_msg/srv/stop_capture.hpp>
#include <hik_camera_msg/srv/stop_recording.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace hik_camera
{

class RosBridge : public std::enable_shared_from_this<RosBridge>
{
public:
  explicit RosBridge(const rclcpp::Node::SharedPtr & node);

  PtpConfig load_config_from_params() const;
  RosHooks & make_hooks();

  void bind_session(AcquisitionSession session);

  void handle_stop_capture(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StopCapture::Request> /*request*/,
    std::shared_ptr<hik_camera_msg::srv::StopCapture::Response> response);

  void handle_start_recording(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StartRecording::Request> request,
    std::shared_ptr<hik_camera_msg::srv::StartRecording::Response> response);

  void handle_stop_recording(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::StopRecording::Request> /*request*/,
    std::shared_ptr<hik_camera_msg::srv::StopRecording::Response> response);

  void handle_reset_statistics(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Request> /*request*/,
    std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Response> response);

private:
  void on_main_loop_tick(const MainLoopSnapshot & snap);
  void on_burst(const BurstEvent & ev);
  void publish_statistics(
    const MainLoopSnapshot & snap,
    const std::vector<double> & spread_ok,
    const std::vector<double> & burst_ms);
  void publish_camera_images(std::vector<Camera> & cams, int opened);
  void setup_diagnostics();
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);

  rclcpp::Node::SharedPtr node_;
  RosHooks hooks_;
  AcquisitionSession session_;
  std::mutex session_mtx_;

  rclcpp::Publisher<hik_camera_msg::msg::CameraStatistics>::SharedPtr stats_pub_;
  rclcpp::Publisher<hik_camera_msg::msg::BurstStatistics>::SharedPtr burst_pub_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> image_pubs_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr> info_pubs_;

  rclcpp::Service<hik_camera_msg::srv::StopCapture>::SharedPtr stop_capture_srv_;
  rclcpp::Service<hik_camera_msg::srv::StartRecording>::SharedPtr start_recording_srv_;
  rclcpp::Service<hik_camera_msg::srv::StopRecording>::SharedPtr stop_recording_srv_;
  rclcpp::Service<hik_camera_msg::srv::ResetStatistics>::SharedPtr reset_stats_srv_;

  std::unique_ptr<diagnostic_updater::Updater> diag_updater_;
  bool latency_statistics_enable_ = true;
  double last_stats_publish_sec_ = 0;
  std::string save_directory_;
};

}  // namespace hik_camera
