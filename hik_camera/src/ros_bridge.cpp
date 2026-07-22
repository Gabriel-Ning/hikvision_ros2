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
#include <cmath>
#include <utility>

namespace hik_camera
{

namespace
{

void fill_uncalibrated_camera_info(
  sensor_msgs::msg::CameraInfo & info, uint32_t width,
  uint32_t height)
{
  info.width = width;
  info.height = height;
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
  camera_frame_id_ = get_string_param(
    node_, "camera_frame_id", "camera_optical_frame");
  camera_calibration_url_ = get_string_param(node_, "camera_calibration_url", "");
  image_encoding_ = get_string_param(node_, "image_encoding", "bayer_rggb8");
  camera_names_ = get_string_array_param(node_, "camera_names", {});
  camera_frame_ids_ = get_string_array_param(node_, "camera_frame_ids", {});
  camera_calibration_urls_ = get_string_array_param(node_, "camera_calibration_urls", {});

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

RosBridge::~RosBridge()
{
  stop_publish_worker();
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
  cfg.inter_packet_delay_us = get_int_param(
    node_, "inter_packet_delay_us", cfg.inter_packet_delay_us);
  cfg.frame_transmission_delay_step_us = get_int_param(
    node_, "frame_transmission_delay_step_us", cfg.frame_transmission_delay_step_us);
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
  cfg.action_clock_refresh_sec = get_int_param(
    node_, "action_clock_refresh_sec", cfg.action_clock_refresh_sec);
  cfg.ptp_monitor_interval_sec = get_int_param(
    node_, "ptp_monitor_interval_sec", cfg.ptp_monitor_interval_sec);
  cfg.frame_wait_ms = get_int_param(node_, "frame_wait_ms", cfg.frame_wait_ms);
  cfg.stats_interval_sec = get_int_param(
    node_, "stats_interval_sec", cfg.stats_interval_sec);
  cfg.run_duration_sec = get_int_param(node_, "run_duration_sec", cfg.run_duration_sec);
  cfg.stats_csv_path = get_string_param(node_, "stats_csv_path", cfg.stats_csv_path);
  cfg.frame_profile_csv = get_string_param(
    node_, "frame_profile_csv", cfg.frame_profile_csv);
  cfg.image_encoding = get_string_param(node_, "image_encoding", cfg.image_encoding);
  cfg.save_directory = get_string_param(node_, "save_directory", cfg.save_directory);
  cfg.ptp_enable = get_bool_param(node_, "ptp_enable", cfg.ptp_enable);
  cfg.ptp_strict_mode = get_bool_param(node_, "ptp_strict_mode", cfg.ptp_strict_mode);
  cfg.ptp_loss_policy = get_string_param(node_, "ptp_loss_policy", cfg.ptp_loss_policy);
  cfg.scheduled_action_fallback = get_string_param(
    node_, "scheduled_action_fallback", cfg.scheduled_action_fallback);
  cfg.display_enable = get_bool_param(node_, "display_enable", cfg.display_enable);
  cfg.record_enable = get_bool_param(node_, "record_enable", cfg.record_enable);
  cfg.latency_statistics_enable = get_bool_param(
    node_, "latency_statistics_enable", cfg.latency_statistics_enable);
  cfg.single_camera_mode = get_bool_param(node_, "single_camera_mode", cfg.single_camera_mode);
  cfg.validate_only = get_bool_param(node_, "validate_only", cfg.validate_only);
  cfg.stable_identity_enable = get_bool_param(
    node_, "stable_identity_enable", cfg.stable_identity_enable);
  cfg.camera_names = camera_names_;
  cfg.camera_serials = get_string_array_param(node_, "camera_serials", cfg.camera_serials);
  cfg.camera_frame_ids = camera_frame_ids_;
  cfg.camera_calibration_urls = camera_calibration_urls_;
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
  hooks_.on_session_stopping = [self]() {
    self->stop_publish_worker();
  };
  return hooks_;
}

void RosBridge::bind_session(AcquisitionSession session)
{
  stop_publish_worker();
  std::lock_guard<std::mutex> lk(session_mtx_);
  session_ = std::move(session);
  save_directory_ = session_.save_directory;

  image_pubs_.clear();
  info_pubs_.clear();
  metadata_pubs_.clear();
  last_published_frame_counts_.assign(static_cast<size_t>(session_.opened), 0);
  published_image_count_.store(0);
  last_diagnostic_publish_count_ = 0;
  last_diagnostic_publish_time_ = node_->get_clock()->now().seconds();
  monotonic_to_ros_time_offset_ns_ = node_->get_clock()->now().nanoseconds() -
    static_cast<int64_t>(ptp_monotonic_now_ns());
  image_publish_rate_ = 0.0;
  camera_info_manager_.reset();
  camera_infos_.assign(static_cast<size_t>(session_.opened), sensor_msgs::msg::CameraInfo{});
  camera_calibrated_.assign(static_cast<size_t>(session_.opened), false);
  calibration_loaded_ = false;
  if (session_.opened == 1 && camera_calibration_urls_.empty() &&
    !camera_calibration_url_.empty())
  {
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
      node_.get(), session_.cams->at(0).serial, camera_calibration_url_);
    calibration_loaded_ = camera_info_manager_->loadCameraInfo(camera_calibration_url_);
    camera_calibrated_[0] = calibration_loaded_;
    if (calibration_loaded_) {
      camera_infos_[0] = camera_info_manager_->getCameraInfo();
    }
    if (!calibration_loaded_) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Failed to load calibration URL '%s'; publishing uncalibrated CameraInfo",
        camera_calibration_url_.c_str());
    }
  } else if (!camera_calibration_urls_.empty()) {
    camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(node_.get());
    for (int i = 0; i < session_.opened; ++i) {
      const std::string & url = camera_calibration_urls_[i];
      if (url.empty()) {
        continue;
      }
      camera_info_manager_->setCameraName(session_.cams->at(i).serial);
      camera_calibrated_[i] = camera_info_manager_->loadCameraInfo(url);
      if (camera_calibrated_[i]) {
        camera_infos_[i] = camera_info_manager_->getCameraInfo();
      } else {
        RCLCPP_ERROR(
          node_->get_logger(),
          "Failed to load calibration for %s from '%s'; publishing uncalibrated CameraInfo",
          session_.cams->at(i).serial.c_str(), url.c_str());
      }
    }
  }
  for (int i = 0; i < session_.opened; ++i) {
    const std::string prefix = camera_names_.empty() ?
      "/cam_" + std::to_string(i) + "/hik_camera" :
      "/cameras/" + camera_names_[i];
    image_pubs_.push_back(
      node_->create_publisher<sensor_msgs::msg::Image>(
        prefix + "/image_raw", rclcpp::SensorDataQoS()));
    info_pubs_.push_back(
      node_->create_publisher<sensor_msgs::msg::CameraInfo>(
        prefix + "/camera_info", rclcpp::SensorDataQoS()));
    metadata_pubs_.push_back(
      node_->create_publisher<hik_camera_msg::msg::FrameMetadata>(
        prefix + "/metadata", rclcpp::SensorDataQoS()));
  }
  start_publish_worker();
}

void RosBridge::handle_stop_capture(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::StopCapture::Request>/*request*/,
  std::shared_ptr<hik_camera_msg::srv::StopCapture::Response> response)
{
  hooks_.request_quit.store(true);
  response->success = true;
  response->message = "stop requested";
}

void RosBridge::handle_start_recording(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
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
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::StopRecording::Request>/*request*/,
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
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<hik_camera_msg::srv::ResetStatistics::Request>/*request*/,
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

void RosBridge::start_publish_worker()
{
  if (!session_.actx || !session_.actx->publish_queue || !session_.cams) {
    return;
  }
  auto queue = session_.actx->publish_queue;
  auto * cams = session_.cams;
  const int opened = session_.opened;
  publish_worker_ = std::thread(
    [this, queue, cams, opened]() {
      CapturedBurst burst;
      while (queue->wait_pop(burst)) {
        publish_burst(std::move(burst), *cams, opened);
        burst = CapturedBurst{};
      }
    });
}

void RosBridge::stop_publish_worker()
{
  if (!publish_worker_.joinable()) {
    return;
  }
  std::shared_ptr<BurstFrameQueue> queue;
  {
    std::lock_guard<std::mutex> lk(session_mtx_);
    if (session_.actx) {
      queue = session_.actx->publish_queue;
    }
  }
  if (queue) {
    queue->stop();
  }
  publish_worker_.join();
}

void RosBridge::publish_burst(CapturedBurst burst, std::vector<Camera> & cams, int opened)
{
  for (int i = 0; i < opened && i < static_cast<int>(image_pubs_.size()); ++i) {
    if (static_cast<size_t>(i) >= burst.frames.size()) {
      return;
    }
    auto & item = burst.frames[i];
    cv::Mat & frame = item.raw_frame;
    const CapturedFrameMetadata & metadata = item.metadata;
    if (frame.empty()) {
      continue;
    }
    if (!ptp_is_new_capture_sequence(
        last_published_frame_counts_[i], metadata.capture_sequence))
    {
      continue;
    }
    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(
      ptp_monotonic_to_ros_time_ns(
        metadata.host_receive_monotonic_ns, monotonic_to_ros_time_offset_ns_));
    header.frame_id = !camera_frame_ids_.empty() ? camera_frame_ids_[i] :
      (opened == 1 ? camera_frame_id_ : "cam_" + std::to_string(i) + "_optical_frame");
    auto msg = cv_bridge::CvImage(header, image_encoding_, frame).toImageMsg();
    image_pubs_[i]->publish(*msg);
    published_image_count_.fetch_add(1, std::memory_order_relaxed);
    last_published_frame_counts_[i] = metadata.capture_sequence;

    sensor_msgs::msg::CameraInfo info;
    if (i < static_cast<int>(camera_calibrated_.size()) && camera_calibrated_[i]) {
      info = camera_infos_[i];
    } else {
      fill_uncalibrated_camera_info(
        info, static_cast<uint32_t>(frame.cols),
        static_cast<uint32_t>(frame.rows));
    }
    info.header = header;
    info_pubs_[i]->publish(info);

    hik_camera_msg::msg::FrameMetadata metadata_msg;
    metadata_msg.header = header;
    metadata_msg.camera_name = camera_names_.empty() ?
      "cam_" + std::to_string(i) : camera_names_[i];
    metadata_msg.camera_serial = cams[i].serial;
    metadata_msg.capture_sequence = metadata.capture_sequence;
    metadata_msg.frame_number = metadata.frame_number;
    metadata_msg.trigger_index = metadata.trigger_index;
    metadata_msg.device_timestamp_ns = metadata.device_timestamp_ns;
    metadata_msg.device_timestamp_ptp_locked =
      cams[i].ptp_locked.load(std::memory_order_acquire);
    metadata_msg.device_timestamp_ros_time_valid = false;
    metadata_msg.host_receive_monotonic_ns = metadata.host_receive_monotonic_ns;
    metadata_msg.exposure_time_us = metadata.exposure_time_us;
    metadata_msg.exposure_time_valid =
      metadata.exposure_time_source != CapturedFrameMetadata::kValueSourceUnknown;
    metadata_msg.exposure_time_source = metadata.exposure_time_source;
    metadata_msg.gain_db = metadata.gain_db;
    metadata_msg.gain_valid =
      metadata.gain_source != CapturedFrameMetadata::kValueSourceUnknown;
    metadata_msg.gain_source = metadata.gain_source;
    metadata_msg.lost_packet_count = metadata.lost_packet_count;
    metadata_msg.width = metadata.width;
    metadata_msg.height = metadata.height;
    metadata_msg.encoding = image_encoding_;
    metadata_pubs_[i]->publish(metadata_msg);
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
  if (snap.actx && snap.actx->publish_queue) {
    const BurstQueueStatistics queue_stats = snap.actx->publish_queue->statistics();
    msg.sync.publish_queue_depth = static_cast<uint32_t>(queue_stats.depth);
    msg.sync.publish_queue_high_watermark =
      static_cast<uint32_t>(queue_stats.high_watermark);
    msg.sync.publish_bursts_dropped_incomplete = queue_stats.dropped_incomplete;
    msg.sync.publish_bursts_dropped_complete = queue_stats.dropped_complete;
    msg.sync.publish_late_frames = queue_stats.late_frames;
    msg.sync.publish_duplicate_frames = queue_stats.duplicate_frames;
  }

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
    if (!camera_frame_ids_.empty()) {
      cam.header.frame_id = camera_frame_ids_[i];
    }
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
    msg.cameras.push_back(std::move(cam));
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

  const double now = node_->get_clock()->now().seconds();
  const double elapsed = now - last_diagnostic_publish_time_;
  const uint64_t published = published_image_count_.load(std::memory_order_relaxed);
  if (elapsed >= 0.5) {
    image_publish_rate_ = static_cast<double>(published - last_diagnostic_publish_count_) / elapsed;
    last_diagnostic_publish_count_ = published;
    last_diagnostic_publish_time_ = now;
  }
  stat.add("ros_images_published", static_cast<int>(published));
  stat.add("ros_image_publish_rate_hz", image_publish_rate_);

  BurstQueueStatistics queue_stats;
  if (session_.actx && session_.actx->publish_queue) {
    queue_stats = session_.actx->publish_queue->statistics();
  }
  stat.add("publish_queue_depth", static_cast<int>(queue_stats.depth));
  stat.add("publish_queue_high_watermark", static_cast<int>(queue_stats.high_watermark));
  stat.add(
    "publish_bursts_dropped_incomplete",
    static_cast<int64_t>(queue_stats.dropped_incomplete));
  stat.add(
    "publish_bursts_dropped_complete",
    static_cast<int64_t>(queue_stats.dropped_complete));
  stat.add("publish_late_frames", static_cast<int64_t>(queue_stats.late_frames));
  stat.add("publish_duplicate_frames", static_cast<int64_t>(queue_stats.duplicate_frames));

  if (queue_stats.dropped_incomplete > 0 || queue_stats.dropped_complete > 0) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "capture burst loss detected");
  } else if (queue_stats.late_frames > 0 || queue_stats.duplicate_frames > 0) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "unexpected capture frames detected");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "capturing");
  }
}

}  // namespace hik_camera
