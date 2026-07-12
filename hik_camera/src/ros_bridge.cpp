#include "hik_camera/ros_bridge.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <hik_camera_msg/msg/burst_statistics.hpp>
#include <hik_camera_msg/msg/camera_statistics.hpp>
#include <hik_camera_msg/srv/reset_statistics.hpp>
#include <hik_camera_msg/srv/start_recording.hpp>
#include <hik_camera_msg/srv/stop_capture.hpp>
#include <hik_camera_msg/srv/stop_recording.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <utility>

namespace hik_camera
{

namespace
{

void fill_default_camera_info(sensor_msgs::msg::CameraInfo & info, uint32_t width, uint32_t height)
{
  info.width = width;
  info.height = height;
  const double fx = static_cast<double>(width);
  const double fy = static_cast<double>(width);
  const double cx = static_cast<double>(width) * 0.5;
  const double cy = static_cast<double>(height) * 0.5;
  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  info.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 1.0, 0.0};
  info.distortion_model = "plumb_bob";
  info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
}

std::vector<std::string> get_string_array_param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  const std::vector<std::string> & default_val)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, default_val);
  }
  const rclcpp::Parameter param = node->get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
    return param.as_string_array();
  }
  return default_val;
}

int get_int_param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  int default_val)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, default_val);
  }
  const rclcpp::Parameter param = node->get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return static_cast<int>(param.as_int());
  }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return static_cast<int>(param.as_double());
  }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
    return param.as_bool() ? 1 : 0;
  }
  return default_val;
}

bool get_bool_param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  bool default_val)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, default_val);
  }
  return node->get_parameter(name).as_bool();
}

std::string get_string_param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  const std::string & default_val)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, default_val);
  }
  return node->get_parameter(name).as_string();
}

double get_double_param(
  const rclcpp::Node::SharedPtr & node,
  const std::string & name,
  double default_val)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, default_val);
  }
  return node->get_parameter(name).as_double();
}

}  // namespace

RosBridge::RosBridge(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  latency_statistics_enable_ = get_bool_param(node_, "latency_statistics_enable", true);
  save_directory_ = get_string_param(node_, "save_directory", "/tmp/rec");

  stats_pub_ = node_->create_publisher<hik_camera_msg::msg::CameraStatistics>(
    "statistics", rclcpp::QoS(10));
  if (latency_statistics_enable_) {
    burst_pub_ = node_->create_publisher<hik_camera_msg::msg::BurstStatistics>(
      "burst", rclcpp::QoS(100));
  }

  stop_capture_srv_ = node_->create_service<hik_camera_msg::srv::StopCapture>(
    "stop_capture",
    std::bind(
      &RosBridge::handle_stop_capture, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  start_recording_srv_ = node_->create_service<hik_camera_msg::srv::StartRecording>(
    "start_recording",
    std::bind(
      &RosBridge::handle_start_recording, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  stop_recording_srv_ = node_->create_service<hik_camera_msg::srv::StopRecording>(
    "stop_recording",
    std::bind(
      &RosBridge::handle_stop_recording, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  reset_stats_srv_ = node_->create_service<hik_camera_msg::srv::ResetStatistics>(
    "reset_statistics",
    std::bind(
      &RosBridge::handle_reset_statistics, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));

  setup_diagnostics();
}

PtpConfig RosBridge::load_config_from_params() const
{
  PtpConfig cfg;
  cfg.width = get_int_param(node_, "width", cfg.width);
  cfg.height = get_int_param(node_, "height", cfg.height);
  cfg.frame_rate = static_cast<float>(get_double_param(
      node_, "frame_rate", static_cast<double>(cfg.frame_rate)));
  cfg.ptp_wait_sec = get_int_param(node_, "ptp_wait_sec", cfg.ptp_wait_sec);
  cfg.max_cameras = get_int_param(node_, "max_cameras", cfg.max_cameras);
  cfg.packet_size = get_int_param(node_, "packet_size", cfg.packet_size);
  cfg.exposure_us = static_cast<float>(get_double_param(
      node_, "exposure_us", static_cast<double>(cfg.exposure_us)));
  cfg.gain_db = static_cast<float>(get_double_param(
      node_, "gain_db", static_cast<double>(cfg.gain_db)));
  cfg.action_device_key = static_cast<unsigned>(get_int_param(
      node_, "action_device_key", static_cast<int>(cfg.action_device_key)));
  cfg.action_group_key = static_cast<unsigned>(get_int_param(
      node_, "action_group_key", static_cast<int>(cfg.action_group_key)));
  cfg.action_group_mask = static_cast<unsigned>(get_int_param(
      node_, "action_group_mask", static_cast<int>(cfg.action_group_mask)));
  cfg.action_ack_ms = get_int_param(node_, "action_ack_ms", cfg.action_ack_ms);
  cfg.action_time_enable = get_int_param(node_, "action_time_enable", cfg.action_time_enable);
  cfg.action_lead_ms = get_int_param(node_, "action_lead_ms", cfg.action_lead_ms);
  cfg.frame_wait_ms = get_int_param(node_, "frame_wait_ms", cfg.frame_wait_ms);
  cfg.stats_interval_sec = get_int_param(
    node_, "stats_interval_sec", cfg.stats_interval_sec);
  cfg.run_duration_sec = get_int_param(node_, "run_duration_sec", cfg.run_duration_sec);
  cfg.stats_csv_path = get_string_param(node_, "stats_csv_path", cfg.stats_csv_path);
  cfg.frame_profile_csv = get_string_param(
    node_, "frame_profile_csv", cfg.frame_profile_csv);
  cfg.save_directory = get_string_param(node_, "save_directory", cfg.save_directory);
  cfg.ptp_enable = get_bool_param(node_, "ptp_enable", cfg.ptp_enable);
  cfg.display_enable = get_bool_param(node_, "display_enable", cfg.display_enable);
  cfg.record_enable = get_bool_param(node_, "record_enable", cfg.record_enable);
  cfg.latency_statistics_enable = get_bool_param(
    node_, "latency_statistics_enable", cfg.latency_statistics_enable);
  cfg.camera_serials = get_string_array_param(node_, "camera_serials", cfg.camera_serials);
  return cfg;
}

RosHooks & RosBridge::make_hooks()
{
  auto self = shared_from_this();
  hooks_.should_exit = [self]() {
      return !rclcpp::ok();
    };
  hooks_.on_main_loop_tick = [self](const MainLoopSnapshot & snap) {
      self->on_main_loop_tick(snap);
    };
  hooks_.on_burst = [self](const BurstEvent & ev) {
      self->on_burst(ev);
    };
  hooks_.on_session_started = [self](const AcquisitionSession & session) {
      self->bind_session(session);
    };
  return hooks_;
}

void RosBridge::bind_session(AcquisitionSession session)
{
  std::lock_guard<std::mutex> lk(session_mtx_);
  session_ = std::move(session);
  save_directory_ = session_.save_directory;

  image_pubs_.clear();
  info_pubs_.clear();
  for (int i = 0; i < session_.opened; ++i) {
    const std::string prefix = "/cam_" + std::to_string(i) + "/hik_camera";
    image_pubs_.push_back(node_->create_publisher<sensor_msgs::msg::Image>(
        prefix + "/image_raw", rclcpp::SensorDataQoS()));
    info_pubs_.push_back(node_->create_publisher<sensor_msgs::msg::CameraInfo>(
        prefix + "/camera_info", rclcpp::SensorDataQoS()));
  }
}

void RosBridge::handle_stop_capture(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::StopCapture::Request> /*request*/,
  std::shared_ptr<hik_camera_msg::srv::StopCapture::Response> response)
{
  hooks_.request_quit.store(true);
  response->success = true;
  response->message = "stop requested";
}

void RosBridge::handle_start_recording(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::StartRecording::Request> request,
  std::shared_ptr<hik_camera_msg::srv::StartRecording::Response> response)
{
  if (!request->output_directory.empty()) {
    save_directory_ = request->output_directory;
    std::lock_guard<std::mutex> lk(session_mtx_);
    session_.save_directory = save_directory_;
  }
  hooks_.request_start_recording.store(true);
  response->success = true;
  response->message = "recording start requested";
}

void RosBridge::handle_stop_recording(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::StopRecording::Request> /*request*/,
  std::shared_ptr<hik_camera_msg::srv::StopRecording::Response> response)
{
  hooks_.request_stop_recording.store(true);
  response->success = true;
  response->message = "recording stop requested";
  response->frames_recorded.clear();
  std::lock_guard<std::mutex> lk(session_mtx_);
  if (session_.cams) {
    for (int i = 0; i < session_.opened; ++i) {
      std::lock_guard<std::mutex> wlk(session_.cams->at(i).writerMtx);
      response->frames_recorded.push_back(session_.cams->at(i).framesRecorded);
    }
  }
}

void RosBridge::handle_reset_statistics(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Request> /*request*/,
  std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Response> response)
{
  hooks_.request_reset_statistics.store(true);
  response->success = true;
}

void RosBridge::on_burst(const BurstEvent & ev)
{
  if (!latency_statistics_enable_ || !burst_pub_) {
    return;
  }
  hik_camera_msg::msg::BurstStatistics msg;
  msg.header.stamp = node_->get_clock()->now();
  msg.burst_index = ev.burst_index;
  msg.spread_us = ev.spread_us;
  msg.all_cameras_got = ev.all_got;
  msg.action_to_buffer_ms = ev.action_to_buffer_ms;
  msg.action_ok = ev.action_ok;
  msg.ack_count = static_cast<uint32_t>(ev.ack_count);
  msg.min_frame_num = ev.min_frame_num;
  msg.max_frame_num = ev.max_frame_num;
  burst_pub_->publish(msg);
}

void RosBridge::on_main_loop_tick(const MainLoopSnapshot & snap)
{
  publish_camera_images(*snap.cams, snap.opened);

  if (!latency_statistics_enable_ || !snap.perf) {
    return;
  }

  const double stats_period = 1.0;
  if (snap.t_now - last_stats_publish_sec_ < stats_period) {
    if (diag_updater_) {
      diag_updater_->force_update();
    }
    return;
  }
  last_stats_publish_sec_ = snap.t_now;

  std::vector<double> spread_ok;
  std::vector<double> burst_ms;
  {
    std::lock_guard<std::mutex> lk(snap.perf->mtx);
    spread_ok = snap.perf->spread_us_ok;
    burst_ms = snap.perf->action_to_buffer_ms;
  }
  publish_statistics(snap, spread_ok, burst_ms);

  if (diag_updater_) {
    diag_updater_->force_update();
  }
}

void RosBridge::publish_camera_images(std::vector<Camera> & cams, int opened)
{
  const auto stamp = node_->get_clock()->now();
  for (int i = 0; i < opened && i < static_cast<int>(image_pubs_.size()); ++i) {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lk(cams[i].displayMtx);
      if (cams[i].displayFrame.empty()) {
        continue;
      }
      cams[i].displayFrame.copyTo(frame);
    }
    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = "cam_" + std::to_string(i) + "_optical_frame";
    auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
    image_pubs_[i]->publish(*msg);

    sensor_msgs::msg::CameraInfo info;
    info.header = header;
    fill_default_camera_info(info, static_cast<uint32_t>(frame.cols),
                             static_cast<uint32_t>(frame.rows));
    info_pubs_[i]->publish(info);
  }
}

void RosBridge::publish_statistics(
  const MainLoopSnapshot & snap,
  const std::vector<double> & spread_ok,
  const std::vector<double> & burst_ms)
{
  if (!snap.perf || !snap.cams) {
    return;
  }

  hik_camera_msg::msg::CameraStatistics msg;
  msg.header.stamp = node_->get_clock()->now();

  uint64_t bursts = 0;
  uint64_t bursts_ok = 0;
  uint64_t bursts_miss = 0;
  uint64_t actions_sent = 0;
  uint64_t action_fail = 0;
  double eff_fps = 0;
  double action_fps = 0;
  double spread_last = 0;
  double spread_p50 = 0;
  double burst_ms_last = 0;
  {
    std::lock_guard<std::mutex> lk(snap.perf->mtx);
    bursts = snap.perf->bursts;
    bursts_ok = snap.perf->bursts_ok;
    bursts_miss = snap.perf->bursts_miss;
    actions_sent = snap.perf->actions_sent;
    action_fail = snap.perf->action_fail;
    eff_fps = snap.perf->effective_fps;
    action_fps = snap.perf->action_fps;
    spread_last = snap.perf->spread_us_last;
    spread_p50 = snap.perf->spread_us_p50;
    burst_ms_last = snap.perf->action_to_buffer_ms_last;
  }

  msg.sync.host_frame_count_skew = ptp_host_count_skew(*snap.cams, snap.opened);
  msg.sync.ptp_master_count = snap.master_count;
  msg.sync.ptp_slave_count = snap.slave_count;
  msg.sync.effective_fps = eff_fps;
  msg.sync.action_fps = action_fps;
  msg.sync.bursts_total = bursts;
  msg.sync.bursts_ok = bursts_ok;
  msg.sync.bursts_miss = bursts_miss;
  msg.sync.actions_sent = actions_sent;
  msg.sync.action_fail = action_fail;
  msg.sync.burst_ok_rate = bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0;

  msg.latency.spread_us_last = spread_last;
  msg.latency.spread_us_p50 = spread_p50;
  msg.latency.spread_us_p95 = ptp_percentile(spread_ok, 0.95);
  msg.latency.action_to_buffer_ms_last = burst_ms_last;
  msg.latency.action_to_buffer_ms_p50 = ptp_percentile(burst_ms, 0.50);
  msg.latency.action_to_buffer_ms_p95 = ptp_percentile(burst_ms, 0.95);
  msg.latency.action_to_buffer_ms_p99 = ptp_percentile(burst_ms, 0.99);

  for (int i = 0; i < snap.opened; ++i) {
    hik_camera_msg::msg::CameraStatus cam;
    cam.header.stamp = msg.header.stamp;
    cam.serial = snap.cams->at(i).serial;
    cam.ip = snap.cams->at(i).ip;
    cam.ptp_status = snap.cams->at(i).ptp_status;
    cam.connected = snap.cams->at(i).handle != nullptr;
    {
      std::lock_guard<std::mutex> tlk(snap.cams->at(i).timingMtx);
      cam.frame_count = snap.cams->at(i).frame_count;
      cam.grab_failures = snap.cams->at(i).grab_failures;
      cam.sync_delta_us = snap.cams->at(i).last_delta_us;
    }
    {
      std::lock_guard<std::mutex> dlk(snap.cams->at(i).displayMtx);
      cam.camera_fps = snap.cams->at(i).fps;
    }
    {
      std::lock_guard<std::mutex> wlk(snap.cams->at(i).writerMtx);
      cam.recording = snap.cams->at(i).recording;
      cam.record_path = snap.cams->at(i).filePath;
    }
    msg.cameras.push_back(cam);
  }

  stats_pub_->publish(msg);
}

void RosBridge::setup_diagnostics()
{
  diag_updater_ = std::make_unique<diagnostic_updater::Updater>(node_);
  diag_updater_->setHardwareID("hikrobot_gige_ptp");
  diag_updater_->add("hik_camera", this, &RosBridge::produce_diagnostics);
}

void RosBridge::produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  std::lock_guard<std::mutex> lk(session_mtx_);
  if (!session_.perf || !session_.cams) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "initializing");
    return;
  }

  double action_fps = 0;
  double eff_fps = 0;
  uint64_t bursts = 0;
  uint64_t bursts_ok = 0;
  {
    std::lock_guard<std::mutex> plk(session_.perf->mtx);
    action_fps = session_.perf->action_fps;
    eff_fps = session_.perf->effective_fps;
    bursts = session_.perf->bursts;
    bursts_ok = session_.perf->bursts_ok;
  }

  stat.add("action_fps", action_fps);
  stat.add("effective_fps", eff_fps);
  stat.add("bursts_total", static_cast<int>(bursts));
  stat.add("bursts_ok_pct", bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0);
  stat.add("host_skew", static_cast<int>(ptp_host_count_skew(*session_.cams, session_.opened)));

  stat.summary(
    diagnostic_msgs::msg::DiagnosticStatus::OK,
    "capturing");
}

}  // namespace hik_camera
