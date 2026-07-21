#pragma once

#include <MvCameraControl.h>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace hik_camera
{

constexpr int PTP_MAX_CAM = 8;
constexpr int PTP_DISPLAY_W = 640;
constexpr int PTP_DISPLAY_H = 360;
constexpr int PTP_COLS = 4;
constexpr float PTP_RECORD_FPS = 30.f;

struct FrameTimingEntry
{
  uint64_t host_count = 0;
  double host_buffer_sec = 0;
  uint64_t dev_ts_ns = 0;
  uint64_t dev_frame_num = 0;
};

struct CapturedFrameMetadata
{
  static constexpr uint8_t kValueSourceUnknown = 0;
  static constexpr uint8_t kValueSourceFrameInfo = 1;
  static constexpr uint8_t kValueSourceDeviceReadback = 2;
  uint64_t capture_sequence = 0;
  uint64_t frame_number = 0;
  uint64_t trigger_index = 0;
  uint64_t device_timestamp_ns = 0;
  uint64_t host_receive_monotonic_ns = 0;
  float exposure_time_us = 0.0F;
  float gain_db = 0.0F;
  uint8_t exposure_time_source = kValueSourceUnknown;
  uint8_t gain_source = kValueSourceUnknown;
  uint32_t lost_packet_count = 0;
  uint32_t width = 0;
  uint32_t height = 0;
};

struct Camera
{
  void * handle = nullptr;
  int idx = 0;
  int cap_w = PTP_DISPLAY_W;
  int cap_h = PTP_DISPLAY_H;
  std::string serial;
  std::string ip;
  std::string ptp_status;
  float exposure_time_readback_us = 0.0F;
  float gain_readback_db = 0.0F;

  std::mutex timingMtx;
  uint64_t frame_count = 0;
  uint64_t grab_failures = 0;
  uint64_t lost_packets = 0;
  double last_host_buffer_sec = 0;
  uint64_t last_dev_ts_ns = 0;
  uint64_t last_frame_num = 0;
  int64_t last_delta_us = 0;
  static constexpr size_t kFrameHistSize = 8192;
  FrameTimingEntry frame_hist[kFrameHistSize]{};

  std::mutex frameMtx;
  cv::Mat rawFrame;
  CapturedFrameMetadata latestFrameMetadata;
  // Grab threads may produce multiple frames while the main loop is blocked
  // (e.g. PTP clock refresh). Fixed-capacity ring buffer so ROS publish does
  // not silently skip trigger_index values by overwriting a single "latest".
  struct PendingCapturedFrame
  {
    cv::Mat rawFrame;
    CapturedFrameMetadata metadata;
  };
  static constexpr size_t kPendingRingCapacity = 16;
  struct PendingFrameRing
  {
    PendingCapturedFrame slots[kPendingRingCapacity]{};
    size_t head = 0;   // next pop
    size_t tail = 0;   // next push
    size_t count = 0;
    uint64_t overflow_drops = 0;

    bool empty() const {return count == 0;}
    size_t size() const {return count;}

    void push(PendingCapturedFrame && frame)
    {
      if (count == kPendingRingCapacity) {
        // Drop oldest; keep newest contiguous window for publish.
        head = (head + 1) % kPendingRingCapacity;
        --count;
        ++overflow_drops;
      }
      slots[tail] = std::move(frame);
      tail = (tail + 1) % kPendingRingCapacity;
      ++count;
    }

    // Drain in FIFO order into out (caller publishes then clears).
    void drain_to(std::vector<PendingCapturedFrame> & out)
    {
      out.clear();
      out.reserve(count);
      while (count > 0) {
        out.push_back(std::move(slots[head]));
        slots[head] = PendingCapturedFrame{};
        head = (head + 1) % kPendingRingCapacity;
        --count;
      }
      head = 0;
      tail = 0;
    }
  };
  PendingFrameRing pendingRing;

  std::mutex displayMtx;
  cv::Mat displayFrame;
  double fps = 0;

  std::mutex writerMtx;
  cv::VideoWriter writer;
  bool recording = false;
  std::string filePath;
  uint64_t framesRecorded = 0;
};

struct PerfState
{
  std::mutex mtx;
  uint64_t bursts = 0;
  uint64_t bursts_ok = 0;
  uint64_t bursts_miss = 0;
  uint64_t actions_sent = 0;
  uint64_t scheduled_actions_sent = 0;
  uint64_t action_fail = 0;
  double spread_us_last = 0;
  double spread_us_p50 = 0;
  double action_to_buffer_ms_last = 0;
  double effective_fps = 0;
  double action_fps = 0;
  std::vector<double> spread_us_all;
  std::vector<double> spread_us_ok;
  std::vector<double> action_to_buffer_ms;
  std::deque<double> burst_times;
  std::deque<double> action_times;
};

struct PendingBurst
{
  double action_sec = 0;
  std::vector<uint64_t> prev_counts;
  bool action_ok = false;
  size_t ack_count = 0;
};

class FrameProfileWriter;

struct ActionContext
{
  std::vector<Camera> * cams = nullptr;
  int opened = 0;
  double frame_period_s = 1.0 / 30.0;
  unsigned action_device_key = 1;
  unsigned action_group_key = 1;
  unsigned action_group_mask = 1;
  int action_ack_ms = 0;
  int action_time_enable = 0;
  int action_lead_ms = 20;
  int action_clock_refresh_sec = 10;
  bool scheduled_action_required = false;
  void * ptp_master_handle = nullptr;
  std::atomic<int64_t> ptp_host_offset_ns{std::numeric_limits<int64_t>::min()};
  PerfState * perf = nullptr;
  FrameProfileWriter * profiler = nullptr;
  std::mutex pending_mtx;
  std::deque<PendingBurst> pending;
  std::vector<MV_ACTION_CMD_RESULT> ack_results;
  std::vector<uint64_t> consumed_host_count;
};

struct PtpConfig
{
  int width = PTP_DISPLAY_W;
  int height = PTP_DISPLAY_H;
  float frame_rate = 30.f;
  int ptp_wait_sec = 30;
  int max_cameras = PTP_MAX_CAM;
  int packet_size = 9000;
  int inter_packet_delay_us = 0;
  int frame_transmission_delay_step_us = 0;
  float exposure_us = 10000.f;
  float gain_db = 12.f;
  unsigned action_device_key = 1;
  unsigned action_group_key = 1;
  unsigned action_group_mask = 1;
  int action_ack_ms = 0;
  int action_time_enable = 0;
  int action_lead_ms = 20;
  int action_clock_refresh_sec = 10;
  int ptp_monitor_interval_sec = 1;
  int frame_wait_ms = 200;
  int stats_interval_sec = 5;
  int run_duration_sec = 0;
  std::string stats_csv_path;
  std::string frame_profile_csv;
  std::string save_directory = "/tmp/rec";
  std::string image_encoding = "bayer_rggb8";
  bool ptp_enable = true;
  bool ptp_strict_mode = false;
  std::string ptp_loss_policy = "continue";
  std::string scheduled_action_fallback = "immediate";
  bool display_enable = true;
  bool record_enable = false;
  bool latency_statistics_enable = true;
  bool single_camera_mode = false;
  bool validate_only = false;
  bool stable_identity_enable = false;
  std::vector<std::string> camera_names;
  std::vector<std::string> camera_serials;
  std::vector<std::string> camera_frame_ids;
  std::vector<std::string> camera_calibration_urls;
};

std::string ptp_validate_config(const PtpConfig & config);
std::string ptp_match_camera_serials(
  const std::vector<std::string> & configured_serials,
  const std::vector<std::string> & discovered_serials,
  int max_cameras,
  std::vector<int> & matched_indices);
bool ptp_is_new_capture_sequence(uint64_t last_sequence, uint64_t candidate_sequence);
uint64_t ptp_monotonic_now_ns();
uint64_t ptp_combine_device_timestamp(uint32_t high, uint32_t low);
int64_t ptp_monotonic_to_ros_time_ns(uint64_t monotonic_ns, int64_t offset_ns);
uint64_t ptp_project_action_time_ns(
  uint64_t ptp_reference_ns, uint64_t host_reference_ns,
  uint64_t host_target_ns, uint64_t lead_ns);

struct BurstEvent
{
  uint64_t burst_index = 0;
  double spread_us = 0;
  bool all_got = false;
  double action_to_buffer_ms = 0;
  bool action_ok = false;
  size_t ack_count = 0;
  uint64_t min_frame_num = 0;
  uint64_t max_frame_num = 0;
};

struct MainLoopSnapshot
{
  std::vector<Camera> * cams = nullptr;
  int opened = 0;
  PerfState * perf = nullptr;
  ActionContext * actx = nullptr;
  int master_count = 0;
  int slave_count = 0;
  float target_fps = 30.f;
  double t_now = 0;
};

struct AcquisitionSession
{
  std::vector<Camera> * cams = nullptr;
  int opened = 0;
  PerfState * perf = nullptr;
  ActionContext * actx = nullptr;
  std::string save_directory;
};

struct RosHooks
{
  std::function<bool()> should_exit;
  std::function<void(const MainLoopSnapshot &)> on_main_loop_tick;
  std::function<void(const BurstEvent &)> on_burst;
  std::function<void(const AcquisitionSession &)> on_session_started;

  std::atomic<bool> request_quit{false};
  std::atomic<bool> request_start_recording{false};
  std::atomic<bool> request_stop_recording{false};
  std::atomic<bool> request_reset_statistics{false};
};

PtpConfig ptp_config_from_env();

int run_ptp_action_preview(const PtpConfig & cfg, RosHooks * hooks = nullptr);

void ptp_reset_statistics(PerfState & perf);

void ptp_start_recording(std::vector<Camera> & cams, int opened, const std::string & out_dir);

void ptp_stop_recording(std::vector<Camera> & cams, int opened);

double ptp_percentile(std::vector<double> samples, double p);

uint64_t ptp_host_count_skew(std::vector<Camera> & cams, int opened);

extern std::atomic<bool> g_ptp_exit;

bool ptp_should_exit(const RosHooks * hooks);

}  // namespace hik_camera
