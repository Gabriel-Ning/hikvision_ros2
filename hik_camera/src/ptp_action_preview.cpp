/**
 * PtpActionPreview.cpp
 *
 * 8-camera GigE demo: IEEE1588 PTP clock sync + Action Command trigger + live preview.
 *
 * Camera config:
 *   GevIEEE1588 = true
 *   TriggerMode = On, TriggerSource = Action1
 *   ActionDeviceKey / ActionGroupKey / ActionGroupMask (default 1/1/1)
 *
 * PC issues MV_GIGE_IssueActionCommand at target FPS; grab threads decode Bayer → BGR.
 *
 * Controls (focus OpenCV window):  r=record  s=stop  q=quit
 *
 * Performance (env):
 *   STATS_INTERVAL_SEC=5   console summary interval
 *   STATS_CSV=/tmp/stats.csv  per-burst CSV (action_to_buffer_ms uses host buffer time)
 *   FRAME_PROFILE_CSV=      per-frame timing CSV (profiling; auto in Profile build)
 *   FRAME_WAIT_MS=200      max wait to associate a burst (not included in latency)
 *   ACTION_ACK_MS=0        action ACK timeout (0=no wait, avoids blocking issuer)
 *   EXPOSURE_US=10000      exposure time in microseconds (default 10 ms)
 *   RUN_SEC=0              auto-quit after N seconds (0=interactive)
 *
 * Latency metric (burst_p50 / action_to_buffer_ms):
 *   T0 = Action Command issued
 *   T1 = MV_CC_GetImageBuffer() returns (per camera, in grab thread)
 *   burst latency = max(T1) over cameras - T0
 *   Does NOT include cvtColor/resize/display/poll scheduling.
 *
 * Usage:
 *   pixi run ptp-action-test              # 60Hz 1080p via scripts/ptp_action_preview_test.sh
 *   pixi run ptp-action-test-30           # 30Hz 1080p
 *   RUN_SEC=60 FPS=60 WIDTH=1080 HEIGHT=720 pixi run ptp-action-test
 */

#include "hik_camera/ptp_action_preview.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <deque>
#include <vector>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <sys/stat.h>
#include <thread>
#include <unordered_set>

namespace hik_camera
{

BurstFrameQueue::BurstFrameQueue(size_t camera_count, size_t capacity)
: camera_count_(camera_count), capacity_(std::max<size_t>(1, capacity))
{
}

bool BurstFrameQueue::is_retired_locked(uint64_t trigger_index) const
{
  return std::find(retired_.begin(), retired_.end(), trigger_index) != retired_.end();
}

void BurstFrameQueue::retire_locked(uint64_t trigger_index)
{
  retired_.push_back(trigger_index);
  while (retired_.size() > capacity_ * 2) {
    retired_.pop_front();
  }
}

bool BurstFrameQueue::push(int camera_index, PendingCapturedFrame frame)
{
  if (camera_index < 0 || static_cast<size_t>(camera_index) >= camera_count_) {
    return false;
  }
  if (frame.raw_frame.empty()) {
    return false;
  }
  const uint64_t trigger_index = frame.metadata.trigger_index;
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_ || is_retired_locked(trigger_index)) {
    ++statistics_.late_frames;
    return false;
  }
  auto it = std::find_if(
    bursts_.begin(), bursts_.end(), [trigger_index](const CapturedBurst & candidate) {
      return candidate.trigger_index == trigger_index;
    });
  if (it == bursts_.end()) {
    if (bursts_.size() >= capacity_) {
      CapturedBurst & dropped = bursts_.front();
      if (dropped.frame_count == camera_count_) {
        ++statistics_.dropped_complete;
      } else {
        ++statistics_.dropped_incomplete;
      }
      retire_locked(dropped.trigger_index);
      bursts_.pop_front();
    }
    CapturedBurst burst;
    burst.trigger_index = trigger_index;
    burst.frames.resize(camera_count_);
    bursts_.push_back(std::move(burst));
    it = std::prev(bursts_.end());
  }
  const size_t index = static_cast<size_t>(camera_index);
  if (!it->frames[index].raw_frame.empty()) {
    ++statistics_.duplicate_frames;
    return false;
  }
  it->frames[index] = std::move(frame);
  ++it->frame_count;
  statistics_.high_watermark = std::max(statistics_.high_watermark, bursts_.size());
  if (it->frame_count == camera_count_) {
    ready_.notify_one();
  }
  return true;
}

bool BurstFrameQueue::pop_complete_locked(CapturedBurst & burst)
{
  if (bursts_.empty() || bursts_.front().frame_count != camera_count_) {
    return false;
  }
  retire_locked(bursts_.front().trigger_index);
  burst = std::move(bursts_.front());
  bursts_.pop_front();
  return true;
}

bool BurstFrameQueue::wait_pop(CapturedBurst & burst)
{
  std::unique_lock<std::mutex> lock(mutex_);
  ready_.wait(
    lock, [this]() {
      return stopped_ ||
             (!bursts_.empty() && bursts_.front().frame_count == camera_count_);
    });
  return pop_complete_locked(burst);
}

bool BurstFrameQueue::try_pop(CapturedBurst & burst)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pop_complete_locked(burst);
}

void BurstFrameQueue::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  bursts_.clear();
  retired_.clear();
  stopped_ = false;
  statistics_ = BurstQueueStatistics{};
}

void BurstFrameQueue::reset_statistics()
{
  std::lock_guard<std::mutex> lock(mutex_);
  statistics_ = BurstQueueStatistics{};
  statistics_.high_watermark = bursts_.size();
}

void BurstFrameQueue::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
    for (auto it = bursts_.begin(); it != bursts_.end(); ) {
      if (it->frame_count != camera_count_) {
        ++statistics_.dropped_incomplete;
        retire_locked(it->trigger_index);
        it = bursts_.erase(it);
      } else {
        ++it;
      }
    }
  }
  ready_.notify_all();
}

BurstQueueStatistics BurstFrameQueue::statistics() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  BurstQueueStatistics result = statistics_;
  result.depth = bursts_.size();
  return result;
}

static constexpr int GRAB_TIMEOUT_MS = 1000;
static constexpr size_t MAX_PENDING_BURSTS = 512;
static constexpr size_t PERF_SAMPLE_MAX = 10000;

std::atomic<bool> g_ptp_exit{false};

uint64_t ptp_monotonic_now_ns()
{
  using namespace std::chrono;
  return static_cast<uint64_t>(
    duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
}

uint64_t ptp_combine_device_timestamp(uint32_t high, uint32_t low)
{
  return (static_cast<uint64_t>(high) << 32) | static_cast<uint64_t>(low);
}

bool ptp_is_new_capture_sequence(uint64_t last_sequence, uint64_t candidate_sequence)
{
  return candidate_sequence != 0 && candidate_sequence > last_sequence;
}

int64_t ptp_monotonic_to_ros_time_ns(uint64_t monotonic_ns, int64_t offset_ns)
{
  const uint64_t max_ros_ns = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
  if (offset_ns >= 0) {
    const uint64_t positive_offset = static_cast<uint64_t>(offset_ns);
    if (monotonic_ns > max_ros_ns - positive_offset) {
      return std::numeric_limits<int64_t>::max();
    }
    return static_cast<int64_t>(monotonic_ns + positive_offset);
  }
  const uint64_t negative_offset = static_cast<uint64_t>(-(offset_ns + 1)) + 1;
  if (negative_offset >= monotonic_ns) {
    return 0;
  }
  const uint64_t converted = monotonic_ns - negative_offset;
  if (converted > max_ros_ns) {
    return std::numeric_limits<int64_t>::max();
  }
  return static_cast<int64_t>(converted);
}

uint64_t ptp_project_action_time_ns(
  uint64_t ptp_reference_ns, uint64_t host_reference_ns,
  uint64_t host_target_ns, uint64_t lead_ns)
{
  if (ptp_reference_ns == 0 || host_target_ns < host_reference_ns) {
    return 0;
  }
  const uint64_t host_delta_ns = host_target_ns - host_reference_ns;
  if (host_delta_ns > std::numeric_limits<uint64_t>::max() - lead_ns) {
    return 0;
  }
  const uint64_t projected_delta_ns = host_delta_ns + lead_ns;
  if (ptp_reference_ns >
    std::numeric_limits<uint64_t>::max() - projected_delta_ns)
  {
    return 0;
  }
  return ptp_reference_ns + projected_delta_ns;
}

bool ptp_should_exit(const RosHooks * hooks)
{
  if (g_ptp_exit.load(std::memory_order_relaxed)) {
    return true;
  }
  if (hooks && hooks->request_quit.load(std::memory_order_relaxed)) {
    return true;
  }
  if (hooks && hooks->should_exit && hooks->should_exit()) {
    return true;
  }
  return false;
}

static int EnvInt(const char * name, int default_val)
{
  const char * v = std::getenv(name);
  return v ? std::atoi(v) : default_val;
}

static float EnvFloat(const char * name, float default_val)
{
  const char * v = std::getenv(name);
  return v ? static_cast<float>(std::atof(v)) : default_val;
}

static const char * EnvStr(const char * name, const char * default_val)
{
  const char * v = std::getenv(name);
  return v ? v : default_val;
}

static double NowSec()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static double MsBetween(double t0, double t1)
{
  return (t1 - t0) * 1000.0;
}

static double NowMs()
{
  return NowSec() * 1000.0;
}

static uint64_t DevTimestampNs(const MV_FRAME_OUT_INFO_EX & info)
{
  return ptp_combine_device_timestamp(info.nDevTimeStampHigh, info.nDevTimeStampLow);
}

static std::string IpString(unsigned ip)
{
  char buf[32];
  std::snprintf(
    buf, sizeof(buf), "%u.%u.%u.%u",
    (ip >> 24) & 0xff, (ip >> 16) & 0xff,
    (ip >> 8) & 0xff, ip & 0xff);
  return buf;
}

static bool SetInt(void * h, const char * key, int64_t val, bool quiet = false)
{
  const int r = MV_CC_SetIntValueEx(h, key, val);
  if (!quiet && r != MV_OK) {
    std::printf("  warn SetInt(%s) [0x%x]\n", key, r);
  }
  return r == MV_OK;
}

static bool GetInt(void * h, const char * key, int64_t & value)
{
  MVCC_INTVALUE_EX result{};
  if (MV_CC_GetIntValueEx(h, key, &result) != MV_OK) {
    return false;
  }
  value = result.nCurValue;
  return true;
}

static void ConfigureTransportDelay(
  void * h, int camera_index, int inter_packet_delay_us,
  int frame_transmission_delay_step_us)
{
  if (inter_packet_delay_us == 0 && frame_transmission_delay_step_us == 0) {
    return;
  }
  int64_t tick_frequency_hz = 0;
  if (!GetInt(h, "GevTimestampTickFrequency", tick_frequency_hz) ||
    tick_frequency_hz <= 0)
  {
    std::printf("  warn transport shaping unavailable: no timestamp tick frequency\n");
    return;
  }
  const auto us_to_ticks = [tick_frequency_hz](int64_t microseconds) {
    return microseconds * tick_frequency_hz / 1000000LL;
  };
  const int64_t packet_delay_ticks = us_to_ticks(inter_packet_delay_us);
  const int64_t frame_delay_us =
    static_cast<int64_t>(camera_index) * frame_transmission_delay_step_us;
  const int64_t frame_delay_ticks = us_to_ticks(frame_delay_us);
  const bool packet_ok = SetInt(h, "GevSCPD", packet_delay_ticks, true);
  const bool frame_ok = frame_delay_us == 0 ||
    SetInt(h, "GevSCFTD", frame_delay_ticks, true);
  std::printf(
    "  transport shaping: tick=%lld Hz GevSCPD=%lld (%d us) "
    "GevSCFTD=%lld (%lld us) [%s]\n",
    static_cast<long long>(tick_frequency_hz),
    static_cast<long long>(packet_delay_ticks), inter_packet_delay_us,
    static_cast<long long>(frame_delay_ticks), static_cast<long long>(frame_delay_us),
    packet_ok && frame_ok ? "ok" : "unsupported");
}

static bool SetBool(void * h, const char * key, bool val, bool quiet = false)
{
  const int r = MV_CC_SetBoolValue(h, key, val);
  if (!quiet && r != MV_OK) {
    std::printf("  warn SetBool(%s) [0x%x]\n", key, r);
  }
  return r == MV_OK;
}

static bool SetFloat(void * h, const char * key, float val, bool quiet = false)
{
  const int r = MV_CC_SetFloatValue(h, key, val);
  if (!quiet && r != MV_OK) {
    std::printf("  warn SetFloat(%s, %.3f) [0x%x]\n", key, val, r);
  }
  return r == MV_OK;
}

static float GetFloat(void * h, const char * key)
{
  MVCC_FLOATVALUE value{};
  return MV_CC_GetFloatValue(h, key, &value) == MV_OK ? value.fCurValue : 0.0F;
}

static void EnableFrameMetadataChunks(void * h)
{
  if (!SetBool(h, "ChunkModeActive", true, true)) {
    std::printf("  frame chunks: unsupported; using device-node readback\n");
    return;
  }
  MVCC_ENUMVALUE selectors{};
  if (MV_CC_GetEnumValue(h, "ChunkSelector", &selectors) != MV_OK) {
    std::printf("  frame chunks: ChunkSelector unavailable\n");
    return;
  }
  static const std::vector<std::string> wanted{
    "timestamp", "exposure", "gain", "framecounter", "trigger"};
  for (unsigned i = 0; i < selectors.nSupportedNum; ++i) {
    MVCC_ENUMENTRY entry{};
    entry.nValue = selectors.nSupportValue[i];
    if (MV_CC_GetEnumEntrySymbolic(h, "ChunkSelector", &entry) != MV_OK) {
      continue;
    }
    std::string symbolic(entry.chSymbolic);
    std::transform(
      symbolic.begin(), symbolic.end(), symbolic.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    const bool selected = std::any_of(
      wanted.begin(), wanted.end(),
      [&symbolic](const std::string & token) {return symbolic.find(token) != std::string::npos;});
    if (!selected || MV_CC_SetEnumValue(h, "ChunkSelector", entry.nValue) != MV_OK) {
      continue;
    }
    if (SetBool(h, "ChunkEnable", true, true)) {
      std::printf("  frame chunk enabled: %s\n", entry.chSymbolic);
    }
  }
}

static bool SetEnumStr(void * h, const char * key, const char * val, bool quiet = false)
{
  const int r = MV_CC_SetEnumValueByString(h, key, val);
  if (!quiet && r != MV_OK) {
    std::printf("  warn SetEnum(%s=%s) [0x%x]\n", key, val, r);
  }
  return r == MV_OK;
}

static std::string PtpStatusString(void * h)
{
  MVCC_ENUMVALUE ev{};
  if (MV_CC_GetEnumValue(h, "GevIEEE1588Status", &ev) != MV_OK) {
    return "unknown";
  }
  MVCC_ENUMENTRY entry{};
  entry.nValue = ev.nCurValue;
  if (MV_CC_GetEnumEntrySymbolic(h, "GevIEEE1588Status", &entry) == MV_OK) {
    return entry.chSymbolic;
  }
  return std::to_string(ev.nCurValue);
}

static bool LatchPtpTimestamp(void * handle, int64_t & ts_out)
{
  if (MV_CC_SetCommandValue(handle, "GevTimestampControlLatch") != MV_OK) {
    return false;
  }
  MVCC_INTVALUE_EX iv{};
  if (MV_CC_GetIntValueEx(handle, "GevTimestampValue", &iv) != MV_OK) {
    return false;
  }
  ts_out = iv.nCurValue;
  return true;
}

static bool CalibratePtpTimestampMapping(
  void * handle, uint64_t & ptp_reference_ns, uint64_t & host_reference_ns,
  uint64_t & best_round_trip_ns)
{
  constexpr int kCalibrationSamples = 5;
  best_round_trip_ns = std::numeric_limits<uint64_t>::max();
  bool calibrated = false;
  for (int sample = 0; sample < kCalibrationSamples; ++sample) {
    const uint64_t host_before_ns = ptp_monotonic_now_ns();
    int64_t ptp_ns = 0;
    const bool latched = LatchPtpTimestamp(handle, ptp_ns);
    const uint64_t host_after_ns = ptp_monotonic_now_ns();
    if (!latched || ptp_ns < 0 || host_after_ns < host_before_ns) {
      continue;
    }
    const uint64_t round_trip_ns = host_after_ns - host_before_ns;
    if (round_trip_ns < best_round_trip_ns) {
      best_round_trip_ns = round_trip_ns;
      host_reference_ns = host_before_ns + round_trip_ns / 2;
      ptp_reference_ns = static_cast<uint64_t>(ptp_ns);
      calibrated = true;
    }
  }
  return calibrated;
}

static bool IssueActionCommand(
  unsigned device_key,
  unsigned group_key,
  unsigned group_mask,
  int ack_timeout_ms,
  bool action_time_enable,
  int64_t action_time_ns,
  std::vector<MV_ACTION_CMD_RESULT> & results)
{
  MV_ACTION_CMD_INFO cmd{};
  cmd.nDeviceKey = device_key;
  cmd.nGroupKey = group_key;
  cmd.nGroupMask = group_mask;
  cmd.bActionTimeEnable = action_time_enable ? 1u : 0u;
  cmd.nActionTime = action_time_ns;
  cmd.pBroadcastAddress = "255.255.255.255";
  cmd.nTimeOut = static_cast<unsigned>(ack_timeout_ms);
  cmd.bSpecialNetEnable = 0;
  cmd.nSpecialNetIP = 0;

  MV_ACTION_CMD_RESULT_LIST result_list{};
  result_list.nNumResults = 0;
  result_list.pResults = results.data();

  const int r = MV_GIGE_IssueActionCommand(&cmd, &result_list);
  if (r != MV_OK) {
    return false;
  }

  results.resize(result_list.nNumResults);
  return true;
}

class FrameProfileWriter
{
public:
  void Open(const char * path)
  {
    if (!path || path[0] == '\0') {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    if (out_.is_open()) {
      out_.close();
    }
    out_.open(path);
    if (out_.is_open()) {
      out_ << "CameraID,FrameNumber,DeviceTimestamp,ActionTimestamp,"
        "HostBufferTimestamp,BufferReleaseTimestamp,ConvertFinishTimestamp,"
        "ResizeFinishTimestamp,DisplayTimestamp,"
        "ActionToBuffer(ms),BufferToConvert(ms),ConvertToResize(ms),"
        "ResizeToDisplay(ms),TotalLatency(ms)\n";
    }
  }

  bool IsOpen() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return out_.is_open();
  }

  void WriteRow(
    int cam_id, uint64_t frame_num, uint64_t dev_ts_ns,
    double action_sec, double t_buffer, double t_release,
    double t_convert, double t_resize, double t_display)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!out_.is_open()) {
      return;
    }
    const double action_to_buffer = action_sec > 0 ? MsBetween(action_sec, t_buffer) : 0;
    const double buf_to_convert = MsBetween(t_release, t_convert);
    const double convert_to_resize = MsBetween(t_convert, t_resize);
    const double resize_to_display = MsBetween(t_resize, t_display);
    const double total = action_sec > 0 ? MsBetween(action_sec, t_display) : 0;
    out_ << cam_id << ',' << frame_num << ',' << dev_ts_ns << ','
         << action_sec << ',' << t_buffer << ',' << t_release << ','
         << t_convert << ',' << t_resize << ',' << t_display << ','
         << action_to_buffer << ',' << buf_to_convert << ','
         << convert_to_resize << ',' << resize_to_display << ','
         << total << '\n';
  }

private:
  mutable std::mutex mtx_;
  std::ofstream out_;
};

static void RecordFrameTiming(
  Camera & cam, uint64_t host_count, double host_buffer_sec,
  uint64_t dev_ts_ns, uint64_t dev_frame_num)
{
  FrameTimingEntry & e = cam.frame_hist[host_count % Camera::kFrameHistSize];
  e.host_count = host_count;
  e.host_buffer_sec = host_buffer_sec;
  e.dev_ts_ns = dev_ts_ns;
  e.dev_frame_num = dev_frame_num;
}

static bool LookupFrameTiming(
  const Camera & cam, uint64_t host_count,
  FrameTimingEntry & out)
{
  if (cam.frame_count < host_count) {
    return false;
  }
  const FrameTimingEntry & e = cam.frame_hist[host_count % Camera::kFrameHistSize];
  if (e.host_count != host_count) {
    return false;
  }
  out = e;
  return true;
}

static uint64_t EffectiveWantCount(uint64_t prev_count, uint64_t consumed_through)
{
  uint64_t want = prev_count + 1;
  if (want <= consumed_through) {
    want = consumed_through + 1;
  }
  return want;
}

static void AdvanceConsumedForBurst(
  const std::vector<uint64_t> & prev_counts,
  std::vector<uint64_t> & consumed, int opened)
{
  for (int i = 0; i < opened; ++i) {
    const uint64_t prev = i < static_cast<int>(prev_counts.size()) ?
      prev_counts[i] : 0;
    const uint64_t through = i < static_cast<int>(consumed.size()) ?
      consumed[i] : 0;
    const uint64_t want = EffectiveWantCount(prev, through);
    if (i >= static_cast<int>(consumed.size())) {
      consumed.resize(static_cast<size_t>(i) + 1, 0);
    }
    consumed[i] = want;
  }
}

static void PushPerfSample(std::vector<double> & samples, double value)
{
  samples.push_back(value);
  if (samples.size() > PERF_SAMPLE_MAX) {
    const size_t drop = samples.size() - PERF_SAMPLE_MAX;
    samples.erase(
      samples.begin(),
      samples.begin() + static_cast<std::ptrdiff_t>(drop));
  }
}

uint64_t ptp_host_count_skew(std::vector<Camera> & cams, int opened)
{
  if (opened <= 1) {
    return 0;
  }
  uint64_t mn = UINT64_MAX, mx = 0;
  for (int i = 0; i < opened; ++i) {
    std::lock_guard<std::mutex> lk(cams[i].timingMtx);
    mn = std::min(mn, cams[i].frame_count);
    mx = std::max(mx, cams[i].frame_count);
  }
  return mx - mn;
}

static void SnapshotCounts(
  std::vector<Camera> & cams, int opened,
  std::vector<uint64_t> & counts)
{
  counts.resize(opened);
  for (int i = 0; i < opened; ++i) {
    std::lock_guard<std::mutex> lk(cams[i].timingMtx);
    counts[i] = cams[i].frame_count;
  }
}

static double FindActionTimestamp(ActionContext & actx, int cam_idx, uint64_t host_frame_count)
{
  std::lock_guard<std::mutex> lk(actx.pending_mtx);
  uint64_t through = cam_idx < static_cast<int>(actx.consumed_host_count.size()) ?
    actx.consumed_host_count[cam_idx] : 0;
  for (const auto & burst : actx.pending) {
    if (cam_idx >= static_cast<int>(burst.prev_counts.size())) {
      continue;
    }
    const uint64_t want = EffectiveWantCount(burst.prev_counts[cam_idx], through);
    if (host_frame_count == want) {
      return burst.action_sec;
    }
    through = want;
  }
  return 0.0;
}

static bool TryMeasureBurst(
  std::vector<Camera> & cams, int opened,
  const std::vector<uint64_t> & prev_counts,
  const std::vector<uint64_t> & consumed_through,
  std::vector<uint64_t> & want_counts,
  std::vector<uint64_t> & dev_ts,
  std::vector<uint64_t> & host_ts,
  std::vector<uint64_t> & frame_nums,
  bool & all_got)
{
  dev_ts.assign(opened, 0);
  host_ts.assign(opened, 0);
  frame_nums.assign(opened, 0);
  want_counts.assign(opened, 0);
  all_got = true;

  for (int i = 0; i < opened; ++i) {
    const uint64_t consumed = i < static_cast<int>(consumed_through.size()) ?
      consumed_through[i] : 0;
    const uint64_t want = EffectiveWantCount(prev_counts[i], consumed);
    want_counts[i] = want;

    FrameTimingEntry entry{};
    {
      std::lock_guard<std::mutex> lk(cams[i].timingMtx);
      if (!LookupFrameTiming(cams[i], want, entry)) {
        all_got = false;
        return false;
      }
    }
    dev_ts[i] = entry.dev_ts_ns;
    host_ts[i] = static_cast<uint64_t>(entry.host_buffer_sec * 1e9);
    frame_nums[i] = entry.dev_frame_num;
  }
  for (int i = 1; i < opened; ++i) {
    if (frame_nums[i] != frame_nums[0]) {
      all_got = false;
      return false;
    }
  }
  return true;
}

static double ActionToBufferMs(
  double action_sec, const std::vector<uint64_t> & host_ts_ns,
  int opened, bool all_got)
{
  if (!all_got || action_sec <= 0 || host_ts_ns.empty()) {
    return -1.0;
  }
  uint64_t max_ns = 0;
  for (int i = 0; i < opened; ++i) {
    max_ns = std::max(max_ns, host_ts_ns[i]);
  }
  return MsBetween(action_sec, max_ns / 1e9);
}

static void RecordBurst(
  PerfState & perf, std::vector<Camera> & cams, int opened,
  const std::vector<uint64_t> & dev_ts, bool all_got,
  double spread_us, double action_to_buffer_ms);

static double SpreadUs(const std::vector<uint64_t> & ts, int opened, bool all_got);

static void PollPendingBursts(
  ActionContext & actx, int frame_wait_ms,
  std::ofstream & csv, RosHooks * hooks)
{
  const double now = NowSec();
  const double max_age_s = frame_wait_ms / 1000.0;
  std::deque<PendingBurst> work;
  std::vector<uint64_t> consumed;
  {
    std::lock_guard<std::mutex> lk(actx.pending_mtx);
    work.swap(actx.pending);
    consumed = actx.consumed_host_count;
  }

  std::deque<PendingBurst> keep;
  for (auto & burst : work) {
    std::vector<uint64_t> want_counts;
    std::vector<uint64_t> dev_ts;
    std::vector<uint64_t> host_ts;
    std::vector<uint64_t> frame_nums;
    bool all_got = false;
    const bool ready = TryMeasureBurst(
      *actx.cams, actx.opened, burst.prev_counts,
      consumed, want_counts, dev_ts, host_ts,
      frame_nums, all_got);
    const double age_s = now - burst.action_sec;

    if (!ready && age_s < max_age_s) {
      keep.push_back(std::move(burst));
      continue;
    }

    if (all_got) {
      for (int i = 0; i < actx.opened; ++i) {
        consumed[i] = want_counts[i];
      }
    } else {
      // Miss or timeout: advance FIFO slot so later bursts are not stuck.
      AdvanceConsumedForBurst(burst.prev_counts, consumed, actx.opened);
    }

    const double action_to_buffer_ms =
      ActionToBufferMs(burst.action_sec, host_ts, actx.opened, all_got);
    const double spread = SpreadUs(dev_ts, actx.opened, all_got);
    RecordBurst(
      *actx.perf, *actx.cams, actx.opened, dev_ts, all_got,
      spread, action_to_buffer_ms);

    if (hooks && hooks->on_burst) {
      uint64_t fmin = frame_nums.empty() ? 0 :
        *std::min_element(frame_nums.begin(), frame_nums.end());
      uint64_t fmax = frame_nums.empty() ? 0 :
        *std::max_element(frame_nums.begin(), frame_nums.end());
      uint64_t burst_no = 0;
      {
        std::lock_guard<std::mutex> lk(actx.perf->mtx);
        burst_no = actx.perf->bursts;
      }
      BurstEvent ev{};
      ev.burst_index = burst_no;
      ev.spread_us = spread;
      ev.all_got = all_got;
      ev.action_to_buffer_ms = action_to_buffer_ms;
      ev.action_ok = burst.action_ok;
      ev.ack_count = burst.ack_count;
      ev.min_frame_num = fmin;
      ev.max_frame_num = fmax;
      hooks->on_burst(ev);
    }

    if (csv.is_open()) {
      uint64_t fmin = frame_nums.empty() ? 0 :
        *std::min_element(frame_nums.begin(), frame_nums.end());
      uint64_t fmax = frame_nums.empty() ? 0 :
        *std::max_element(frame_nums.begin(), frame_nums.end());
      uint64_t burst_no = 0;
      {
        std::lock_guard<std::mutex> lk(actx.perf->mtx);
        burst_no = actx.perf->bursts;
      }
      csv << burst_no << "," << spread << "," << (all_got ? 1 : 0) << ","
          << action_to_buffer_ms << "," << (burst.action_ok ? 1 : 0) << ","
          << burst.ack_count << "," << fmin << "," << fmax << "\n";
    }
  }

  {
    std::lock_guard<std::mutex> lk(actx.pending_mtx);
    actx.consumed_host_count = consumed;
    for (auto & b : keep) {
      actx.pending.push_back(std::move(b));
    }
  }
}

static void ActionThreadMain(ActionContext * actx)
{
  using clock = std::chrono::steady_clock;
  auto next_tp = clock::now();
  const auto period = std::chrono::duration_cast<clock::duration>(
    std::chrono::duration<double>(actx->frame_period_s));

  actx->ack_results.resize(static_cast<size_t>(actx->opened));
  actx->consumed_host_count.resize(static_cast<size_t>(actx->opened));
  SnapshotCounts(*actx->cams, actx->opened, actx->consumed_host_count);

  while (!g_ptp_exit.load(std::memory_order_relaxed)) {
    next_tp += period;
    std::this_thread::sleep_until(next_tp);

    PendingBurst burst;
    SnapshotCounts(*actx->cams, actx->opened, burst.prev_counts);

    uint64_t action_time_ns = 0;
    const int64_t ptp_host_offset_ns =
      actx->ptp_host_offset_ns.load(std::memory_order_acquire);
    const bool use_action_time = actx->action_time_enable != 0 &&
      ptp_host_offset_ns != std::numeric_limits<int64_t>::min();
    if (use_action_time) {
      const uint64_t host_target_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          next_tp.time_since_epoch()).count());
      const uint64_t lead_ns =
        static_cast<uint64_t>(actx->action_lead_ms) * 1000000ULL;
      if (host_target_ns <= std::numeric_limits<uint64_t>::max() - lead_ns) {
        action_time_ns = static_cast<uint64_t>(ptp_monotonic_to_ros_time_ns(
            host_target_ns + lead_ns, ptp_host_offset_ns));
      }
    }
    if (actx->action_time_enable != 0 && !use_action_time &&
      actx->scheduled_action_required)
    {
      std::printf("FATAL scheduled action timestamp latch failed; stopping triggers\n");
      g_ptp_exit.store(true, std::memory_order_relaxed);
      break;
    }

    burst.action_sec = NowSec();
    burst.action_ok = IssueActionCommand(
      actx->action_device_key,
      actx->action_group_key,
      actx->action_group_mask,
      actx->action_ack_ms,
      use_action_time, static_cast<int64_t>(action_time_ns),
      actx->ack_results);
    burst.ack_count = actx->ack_results.size();

    {
      std::lock_guard<std::mutex> lk(actx->perf->mtx);
      actx->perf->actions_sent++;
      if (use_action_time) {
        actx->perf->scheduled_actions_sent++;
      }
      if (!burst.action_ok) {
        actx->perf->action_fail++;
      }
      actx->perf->action_times.push_back(burst.action_sec);
      while (!actx->perf->action_times.empty() &&
        burst.action_sec - actx->perf->action_times.front() > 5.0)
      {
        actx->perf->action_times.pop_front();
      }
      if (actx->perf->action_times.size() >= 2) {
        actx->perf->action_fps =
          static_cast<double>(actx->perf->action_times.size() - 1) /
          (actx->perf->action_times.back() -
          actx->perf->action_times.front());
      }
    }

    {
      std::lock_guard<std::mutex> lk(actx->pending_mtx);
      while (actx->pending.size() >= MAX_PENDING_BURSTS) {
        AdvanceConsumedForBurst(
          actx->pending.front().prev_counts,
          actx->consumed_host_count, actx->opened);
        actx->pending.pop_front();
      }
      actx->pending.push_back(std::move(burst));
    }
  }
}

static double SpreadUs(const std::vector<uint64_t> & ts, int opened, bool all_got)
{
  if (!all_got) {
    return -1.0;
  }
  std::vector<uint64_t> v;
  v.reserve(opened);
  for (int i = 0; i < opened; ++i) {
    if (ts[i] != 0) {
      v.push_back(ts[i]);
    }
  }
  if (v.size() < 2) {
    return 0.0;
  }
  const auto [mn, mx] = std::minmax_element(v.begin(), v.end());
  return static_cast<double>(*mx - *mn) / 1000.0;
}

static void UpdatePerCamDelta(
  std::vector<Camera> & cams, int opened,
  const std::vector<uint64_t> & dev_ts, bool all_got)
{
  if (!all_got || dev_ts.empty()) {
    return;
  }
  uint64_t min_ts = dev_ts[0];
  for (int i = 1; i < opened; ++i) {
    if (dev_ts[i] != 0 && dev_ts[i] < min_ts) {
      min_ts = dev_ts[i];
    }
  }
  for (int i = 0; i < opened; ++i) {
    std::lock_guard<std::mutex> lk(cams[i].timingMtx);
    cams[i].last_delta_us = dev_ts[i] != 0 ?
      static_cast<int64_t>((dev_ts[i] - min_ts) / 1000) :
      -1;
  }
}

double ptp_percentile(std::vector<double> v, double p)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  const double idx = p * (v.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  if (lo == hi) {
    return v[lo];
  }
  return v[lo] + (v[hi] - v[lo]) * (idx - lo);
}

static void PrintDistribution(const char * name, const std::vector<double> & samples)
{
  if (samples.empty()) {
    std::printf("  %-28s  (no samples)\n", name);
    return;
  }
  double sum = 0, mn = samples[0], mx = samples[0];
  for (double x : samples) {
    sum += x;
    mn = std::min(mn, x);
    mx = std::max(mx, x);
  }
  const double mean = sum / samples.size();
  double var = 0;
  for (double x : samples) {
    var += (x - mean) * (x - mean);
  }
  const double stddev = samples.size() > 1 ? std::sqrt(var / (samples.size() - 1)) : 0.0;

  std::printf(
    "  %-28s  n=%zu  min=%.2f  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f  mean=%.2f  std=%.2f\n",
    name, samples.size(), mn,
    ptp_percentile(samples, 0.50), ptp_percentile(samples, 0.95),
    ptp_percentile(samples, 0.99), mx, mean, stddev);
}

static void RecordBurst(
  PerfState & perf, std::vector<Camera> & cams, int opened,
  const std::vector<uint64_t> & dev_ts, bool all_got,
  double spread_us, double action_to_buffer_ms)
{
  UpdatePerCamDelta(cams, opened, dev_ts, all_got);

  std::lock_guard<std::mutex> lk(perf.mtx);
  perf.bursts++;
  if (spread_us >= 0) {
    PushPerfSample(perf.spread_us_all, spread_us);
  }
  perf.spread_us_last = spread_us;
  perf.action_to_buffer_ms_last = action_to_buffer_ms;
  if (action_to_buffer_ms > 0) {
    PushPerfSample(perf.action_to_buffer_ms, action_to_buffer_ms);
  }

  if (all_got) {
    perf.bursts_ok++;
    if (spread_us >= 0) {
      PushPerfSample(perf.spread_us_ok, spread_us);
    }
    perf.spread_us_p50 = ptp_percentile(perf.spread_us_ok, 0.50);
  } else {
    perf.bursts_miss++;
  }

  const double now = NowSec();
  perf.burst_times.push_back(now);
  while (!perf.burst_times.empty() && now - perf.burst_times.front() > 5.0) {
    perf.burst_times.pop_front();
  }
  if (perf.burst_times.size() >= 2) {
    perf.effective_fps = static_cast<double>(perf.burst_times.size() - 1) /
      (perf.burst_times.back() - perf.burst_times.front());
  }
}

struct GrabArg
{
  Camera * cam;
  ActionContext * actx;
};

static void * GrabThread(void * arg)
{
  auto * ta = static_cast<GrabArg *>(arg);
  Camera * C = ta->cam;
  ActionContext * actx = ta->actx;

  MV_FRAME_OUT frame{};
  cv::Mat bgrMat;
  std::deque<double> tsBuf;

  while (!g_ptp_exit.load(std::memory_order_relaxed)) {
    const int r = MV_CC_GetImageBuffer(C->handle, &frame, GRAB_TIMEOUT_MS);
    if (r != MV_OK) {
      std::lock_guard<std::mutex> lk(C->timingMtx);
      C->grab_failures++;
      continue;
    }

    // T1: host receives SDK buffer — latency measurement anchor.
    const uint64_t t_buffer_ns = ptp_monotonic_now_ns();
    const double t_buffer = static_cast<double>(t_buffer_ns) * 1e-9;

    const uint64_t dev_ts = DevTimestampNs(frame.stFrameInfo);
    const uint64_t frame_num = frame.stFrameInfo.nFrameNum;
    const uint64_t trigger_index = frame.stFrameInfo.nTriggerIndex;
    const float exposure_time_us = frame.stFrameInfo.fExposureTime;
    const float gain_db = frame.stFrameInfo.fGain;
    const uint32_t lost_packet_count = frame.stFrameInfo.nLostPacket;
    const uint32_t frame_width = frame.stFrameInfo.nExtendWidth != 0 ?
      frame.stFrameInfo.nExtendWidth : frame.stFrameInfo.nWidth;
    const uint32_t frame_height = frame.stFrameInfo.nExtendHeight != 0 ?
      frame.stFrameInfo.nExtendHeight : frame.stFrameInfo.nHeight;

    const uint32_t dataLen = frame.stFrameInfo.nFrameLenEx ?
      frame.stFrameInfo.nFrameLenEx :
      frame.stFrameInfo.nFrameLen;
    const size_t copyLen = std::min(
      static_cast<size_t>(dataLen),
      static_cast<size_t>(C->cap_w * C->cap_h));
    cv::Mat captured_frame(C->cap_h, C->cap_w, CV_8UC1);
    std::memcpy(captured_frame.data, frame.pBufAddr, copyLen);

    uint64_t host_frame_count = 0;
    {
      std::lock_guard<std::mutex> lk(C->timingMtx);
      C->frame_count++;
      C->lost_packets += lost_packet_count;
      host_frame_count = C->frame_count;
      C->last_host_buffer_sec = t_buffer;
      C->last_dev_ts_ns = dev_ts;
      C->last_frame_num = frame_num;
      RecordFrameTiming(*C, host_frame_count, t_buffer, dev_ts, frame_num);
    }

    MV_CC_FreeImageBuffer(C->handle, &frame);
    const double t_release = NowSec();

    bool needs_bgr = actx->display_enable;
    if (!needs_bgr) {
      std::lock_guard<std::mutex> lk(C->writerMtx);
      needs_bgr = C->recording && C->writer.isOpened();
    }
    if (needs_bgr) {
      cv::cvtColor(captured_frame, bgrMat, cv::COLOR_BayerRG2BGR);
    }
    const double t_convert = NowSec();

    const double t_resize = NowSec();

    const double now_ms = NowMs();
    tsBuf.push_back(now_ms);
    while (!tsBuf.empty() && now_ms - tsBuf.front() > 1000.0) {
      tsBuf.pop_front();
    }

    {
      CapturedFrameMetadata metadata;
      metadata.capture_sequence = host_frame_count;
      metadata.frame_number = frame_num;
      metadata.trigger_index = trigger_index;
      metadata.device_timestamp_ns = dev_ts;
      metadata.host_receive_monotonic_ns = t_buffer_ns;
      if (std::isfinite(exposure_time_us) && exposure_time_us > 0.0F) {
        metadata.exposure_time_us = exposure_time_us;
        metadata.exposure_time_source = CapturedFrameMetadata::kValueSourceFrameInfo;
      } else if (C->exposure_time_readback_us > 0.0F) {
        metadata.exposure_time_us = C->exposure_time_readback_us;
        metadata.exposure_time_source = CapturedFrameMetadata::kValueSourceDeviceReadback;
      }
      if (std::isfinite(gain_db) && gain_db != 0.0F) {
        metadata.gain_db = gain_db;
        metadata.gain_source = CapturedFrameMetadata::kValueSourceFrameInfo;
      } else if (std::isfinite(C->gain_readback_db)) {
        metadata.gain_db = C->gain_readback_db;
        metadata.gain_source = CapturedFrameMetadata::kValueSourceDeviceReadback;
      }
      metadata.lost_packet_count = lost_packet_count;
      metadata.width = frame_width;
      metadata.height = frame_height;
      PendingCapturedFrame pending;
      pending.raw_frame = std::move(captured_frame);
      pending.metadata = metadata;
      if (actx->publish_queue) {
        actx->publish_queue->push(C->idx, std::move(pending));
      }
    }
    {
      std::lock_guard<std::mutex> lk(C->displayMtx);
      if (actx->display_enable) {
        bgrMat.copyTo(C->displayFrame);
      }
      C->fps = static_cast<double>(tsBuf.size());
    }
    const double t_display = NowSec();

    if (actx->profiler && actx->profiler->IsOpen()) {
      const double action_sec = FindActionTimestamp(*actx, C->idx, host_frame_count);
      actx->profiler->WriteRow(
        C->idx, frame_num, dev_ts, action_sec,
        t_buffer, t_release, t_convert, t_resize, t_display);
    }

    {
      std::lock_guard<std::mutex> lk(C->writerMtx);
      if (C->recording && C->writer.isOpened()) {
        C->writer.write(bgrMat);
        C->framesRecorded++;
      }
    }
  }
  return nullptr;
}

static void PutShadowText(
  cv::Mat & img, const std::string & text,
  cv::Point org, double scale, cv::Scalar colour,
  int thickness = 1)
{
  cv::putText(
    img, text, org + cv::Point(1, 1), cv::FONT_HERSHEY_SIMPLEX,
    scale, {0, 0, 0}, thickness + 1, cv::LINE_AA);
  cv::putText(
    img, text, org, cv::FONT_HERSHEY_SIMPLEX,
    scale, colour, thickness, cv::LINE_AA);
}

static cv::Mat BuildMosaic(
  std::vector<Camera> & cams, int opened,
  const std::string & statusLine,
  const std::string & perfLine)
{
  const int n = opened;
  const int rows = (n + PTP_COLS - 1) / PTP_COLS;
  cv::Mat mosaic(rows * PTP_DISPLAY_H, PTP_COLS * PTP_DISPLAY_W, CV_8UC3, cv::Scalar(30, 30, 30));

  for (int i = 0; i < n; ++i) {
    const int col = i % PTP_COLS;
    const int row = i / PTP_COLS;
    const cv::Rect roi(col * PTP_DISPLAY_W, row * PTP_DISPLAY_H, PTP_DISPLAY_W, PTP_DISPLAY_H);

    cv::Mat tile;
    double fps = 0;
    std::string ptp;
    int64_t delta_us = -1;
    bool rec = false;
    {
      std::lock_guard<std::mutex> lk(cams[i].displayMtx);
      if (!cams[i].displayFrame.empty()) {
        cams[i].displayFrame.copyTo(tile);
      }
      fps = cams[i].fps;
      ptp = cams[i].ptp_status;
    }
    {
      std::lock_guard<std::mutex> lk(cams[i].timingMtx);
      delta_us = cams[i].last_delta_us;
    }
    {
      std::lock_guard<std::mutex> lk(cams[i].writerMtx);
      rec = cams[i].recording;
    }

    if (tile.empty()) {
      tile = cv::Mat(PTP_DISPLAY_H, PTP_DISPLAY_W, CV_8UC3, cv::Scalar(20, 20, 20));
    } else if (tile.cols != PTP_DISPLAY_W || tile.rows != PTP_DISPLAY_H) {
      cv::resize(tile, tile, cv::Size(PTP_DISPLAY_W, PTP_DISPLAY_H));
    }

    tile.copyTo(mosaic(roi));

    PutShadowText(
      mosaic,
      "#" + std::to_string(i) + "  " + cams[i].serial,
      cv::Point(roi.x + 6, roi.y + 20), 0.45, {220, 220, 220});
    PutShadowText(
      mosaic,
      cams[i].ip + "  " + cv::format("%.1f fps", fps),
      cv::Point(roi.x + 6, roi.y + 40), 0.40, {100, 255, 100});
    PutShadowText(
      mosaic, "PTP: " + ptp,
      cv::Point(roi.x + 6, roi.y + 58), 0.38, {180, 200, 255});
    if (delta_us >= 0) {
      PutShadowText(
        mosaic, cv::format("sync dT %+d us", static_cast<int>(delta_us)),
        cv::Point(roi.x + 6, roi.y + 76), 0.38, {100, 220, 255});
    }

    if (rec) {
      cv::circle(
        mosaic, cv::Point(roi.x + PTP_DISPLAY_W - 18, roi.y + 18),
        8, {0, 0, 220}, -1);
      PutShadowText(
        mosaic, "REC",
        cv::Point(roi.x + PTP_DISPLAY_W - 56, roi.y + 24),
        0.45, {0, 0, 255}, 1);
    }

    cv::rectangle(mosaic, roi, cv::Scalar(60, 60, 60), 1);
  }

  const int legY = rows * PTP_DISPLAY_H - 10;
  const int perfY = legY - 18;
  PutShadowText(mosaic, perfLine, cv::Point(6, perfY), 0.40, {255, 220, 120});
  PutShadowText(mosaic, statusLine, cv::Point(6, legY), 0.42, {180, 180, 180});
  return mosaic;
}

void ptp_start_recording(std::vector<Camera> & cams, int opened, const std::string & outDir)
{
  const int fourcc = cv::VideoWriter::fourcc('a', 'v', 'c', '1');
  for (int i = 0; i < opened; ++i) {
    Camera & C = cams[i];
    std::lock_guard<std::mutex> lk(C.writerMtx);
    if (C.recording) {
      continue;
    }
    C.filePath = outDir + "/cam_" + C.serial + ".mp4";
    C.writer.open(C.filePath, fourcc, PTP_RECORD_FPS, {C.cap_w, C.cap_h});
    if (C.writer.isOpened()) {
      C.recording = true;
      C.framesRecorded = 0;
      std::printf("[cam %d] Recording -> %s\n", C.idx, C.filePath.c_str());
    } else {
      std::fprintf(
        stderr, "[cam %d] VideoWriter failed: %s\n",
        C.idx, C.filePath.c_str());
    }
  }
}

void ptp_stop_recording(std::vector<Camera> & cams, int opened)
{
  for (int i = 0; i < opened; ++i) {
    Camera & C = cams[i];
    std::lock_guard<std::mutex> lk(C.writerMtx);
    if (!C.recording) {
      continue;
    }
    C.recording = false;
    C.writer.release();
    std::printf(
      "[cam %d] Stopped. Frames recorded: %llu -> %s\n",
      C.idx, static_cast<unsigned long long>(C.framesRecorded),
      C.filePath.c_str());
  }
}

static void UpdatePtpStatus(std::vector<Camera> & cams, int opened)
{
  for (int i = 0; i < opened; ++i) {
    cams[i].ptp_status = PtpStatusString(cams[i].handle);
    cams[i].ptp_locked.store(
      cams[i].ptp_status == "Master" || cams[i].ptp_status == "Slave",
      std::memory_order_release);
  }
}

static std::string BuildPerfLine(PerfState & perf, float target_fps)
{
  uint64_t bursts = 0, bursts_ok = 0;
  double spread_p50 = 0, spread_last = 0, eff_fps = 0, action_fps = 0, burst_ms = 0;
  {
    std::lock_guard<std::mutex> lk(perf.mtx);
    bursts = perf.bursts;
    bursts_ok = perf.bursts_ok;
    spread_p50 = perf.spread_us_p50;
    spread_last = perf.spread_us_last;
    eff_fps = perf.effective_fps;
    action_fps = perf.action_fps;
    burst_ms = perf.action_to_buffer_ms_last;
  }
  const double ok_rate = bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0;
  char buf[384];
  std::snprintf(
    buf, sizeof(buf),
    "  SYNC spread: last=%.1f us  p50=%.1f us  |  act->buf=%.1f ms  |  "
    "action=%.1f fps  eff=%.1f fps (target %.1f)  ok=%.1f%%",
    spread_last, spread_p50, burst_ms, action_fps, eff_fps, target_fps, ok_rate);
  return buf;
}

static std::string BuildStatusLine(
  int master_count, int slave_count,
  float action_fps, uint64_t action_count,
  uint64_t action_fail)
{
  char buf[256];
  std::snprintf(
    buf, sizeof(buf),
    "  PTP: %d Master + %d Slave  |  Action %.1f Hz (%llu sent, %llu fail)"
    "  |  r=record  s=stop  q=quit",
    master_count, slave_count, action_fps,
    static_cast<unsigned long long>(action_count),
    static_cast<unsigned long long>(action_fail));
  return buf;
}

static void PrintPerfSummary(
  PerfState & perf, std::vector<Camera> & cams, int opened,
  double run_sec)
{
  std::vector<double> spread_all, spread_ok, burst_ms;
  uint64_t bursts = 0, bursts_ok = 0, bursts_miss = 0;
  uint64_t actions_sent = 0, scheduled_actions_sent = 0, action_fail = 0;
  double action_fps = 0, eff_fps = 0;
  {
    std::lock_guard<std::mutex> lk(perf.mtx);
    spread_all = perf.spread_us_all;
    spread_ok = perf.spread_us_ok;
    burst_ms = perf.action_to_buffer_ms;
    bursts = perf.bursts;
    bursts_ok = perf.bursts_ok;
    bursts_miss = perf.bursts_miss;
    actions_sent = perf.actions_sent;
    scheduled_actions_sent = perf.scheduled_actions_sent;
    action_fail = perf.action_fail;
    action_fps = perf.action_fps;
    eff_fps = perf.effective_fps;
  }

  std::printf("\n=== Performance summary (%.1f s) ===\n", run_sec);
  std::printf(
    "  action commands sent      %llu (fail %llu)\n",
    static_cast<unsigned long long>(actions_sent),
    static_cast<unsigned long long>(action_fail));
  std::printf(
    "  scheduled actions sent    %llu\n",
    static_cast<unsigned long long>(scheduled_actions_sent));
  std::printf(
    "  action send rate          %.2f Hz (rolling action_fps=%.1f)\n",
    run_sec > 0 ? static_cast<double>(actions_sent) / run_sec : 0.0,
    action_fps);
  std::printf(
    "  measured bursts total     %llu\n",
    static_cast<unsigned long long>(bursts));
  std::printf(
    "  bursts all cameras ok     %llu (%.2f%%)\n",
    static_cast<unsigned long long>(bursts_ok),
    bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0);
  std::printf(
    "  bursts missed             %llu\n",
    static_cast<unsigned long long>(bursts_miss));
  std::printf(
    "  effective frame rate      %.2f Hz (rolling eff_fps=%.1f)\n",
    run_sec > 0 ? static_cast<double>(bursts_ok) / run_sec : 0.0,
    eff_fps);
  std::printf("\n=== Inter-camera sync (device timestamp spread, microseconds) ===\n");
  PrintDistribution("spread_us (all bursts)", spread_all);
  PrintDistribution("spread_us (complete bursts)", spread_ok);
  PrintDistribution("action_to_buffer_ms (complete)", burst_ms);
  std::printf("\n=== Per-camera frame rate & errors ===\n");
  for (int i = 0; i < opened; ++i) {
    double fps = 0;
    uint64_t frames = 0, failures = 0, lost_packets = 0;
    {
      std::lock_guard<std::mutex> lk(cams[i].displayMtx);
      fps = cams[i].fps;
    }
    {
      std::lock_guard<std::mutex> lk(cams[i].timingMtx);
      frames = cams[i].frame_count;
      failures = cams[i].grab_failures;
      lost_packets = cams[i].lost_packets;
    }
    std::printf(
      "  [%d] %-20s  fps=%.1f  frames=%llu  grab_fail=%llu  lost_packets=%llu\n",
      i, cams[i].serial.c_str(), fps,
      static_cast<unsigned long long>(frames),
      static_cast<unsigned long long>(failures),
      static_cast<unsigned long long>(lost_packets));
  }
}

#ifndef PTP_FRAME_PROFILING_DEFAULT
#define PTP_FRAME_PROFILING_DEFAULT 0
#endif

void ptp_reset_statistics(PerfState & perf)
{
  std::lock_guard<std::mutex> lk(perf.mtx);
  perf.bursts = 0;
  perf.bursts_ok = 0;
  perf.bursts_miss = 0;
  perf.actions_sent = 0;
  perf.scheduled_actions_sent = 0;
  perf.action_fail = 0;
  perf.spread_us_last = 0;
  perf.spread_us_p50 = 0;
  perf.action_to_buffer_ms_last = 0;
  perf.effective_fps = 0;
  perf.action_fps = 0;
  perf.spread_us_all.clear();
  perf.spread_us_ok.clear();
  perf.action_to_buffer_ms.clear();
  perf.burst_times.clear();
  perf.action_times.clear();
}

PtpConfig ptp_config_from_env()
{
  PtpConfig cfg;
  cfg.width = EnvInt("WIDTH", PTP_DISPLAY_W);
  cfg.height = EnvInt("HEIGHT", PTP_DISPLAY_H);
  cfg.frame_rate = EnvFloat("FPS", 30.f);
  cfg.ptp_wait_sec = EnvInt("PTP_WAIT_SEC", 30);
  cfg.max_cameras = EnvInt("MAX_CAM", PTP_MAX_CAM);
  cfg.packet_size = EnvInt("PACKET_SIZE", 9000);
  cfg.exposure_us = EnvFloat("EXPOSURE_US", 10000.f);
  cfg.action_device_key = static_cast<unsigned>(EnvInt("ACTION_DEVICE_KEY", 1));
  cfg.action_group_key = static_cast<unsigned>(EnvInt("ACTION_GROUP_KEY", 1));
  cfg.action_group_mask = static_cast<unsigned>(EnvInt("ACTION_GROUP_MASK", 1));
  cfg.action_ack_ms = EnvInt("ACTION_ACK_MS", 0);
  cfg.action_time_enable = EnvInt("ACTION_TIME_ENABLE", 0);
  cfg.action_lead_ms = EnvInt("ACTION_LEAD_MS", 20);
  cfg.action_clock_refresh_sec = EnvInt("ACTION_CLOCK_REFRESH_SEC", 10);
  cfg.frame_wait_ms = EnvInt("FRAME_WAIT_MS", 200);
  cfg.stats_interval_sec = EnvInt("STATS_INTERVAL_SEC", 5);
  cfg.run_duration_sec = EnvInt("RUN_SEC", 0);
  cfg.stats_csv_path = EnvStr("STATS_CSV", "");
#if PTP_FRAME_PROFILING_DEFAULT
  const char * profile_csv_default = "/tmp/ptp_frame_profile.csv";
#else
  const char * profile_csv_default = "";
#endif
  cfg.frame_profile_csv = EnvStr("FRAME_PROFILE_CSV", profile_csv_default);
  cfg.save_directory = EnvStr("OUTPUT_DIR", "/tmp/rec");
  cfg.display_enable = EnvInt("DISPLAY_ENABLE", 1) != 0;
  cfg.record_enable = EnvInt("RECORD_ENABLE", 0) != 0;
  return cfg;
}

std::string ptp_validate_config(const PtpConfig & config)
{
  if (config.width <= 0 || config.height <= 0) {
    return "width and height must be positive";
  }
  if (config.frame_rate <= 0.0F || config.frame_rate > 240.0F) {
    return "frame_rate must be in (0, 240] Hz";
  }
  if (config.exposure_us <= 0.0F || config.exposure_us >= 1000000.0F / config.frame_rate) {
    return "exposure_us must be positive and shorter than one frame period";
  }
  if (config.gain_db < 0.0F) {
    return "gain_db must be non-negative";
  }
  if (config.packet_size != 0 && (config.packet_size < 576 || config.packet_size > 9000)) {
    return "packet_size must be 0 (automatic) or in [576, 9000] bytes";
  }
  if (config.inter_packet_delay_us < 0 ||
    config.frame_transmission_delay_step_us < 0)
  {
    return "transport delay values must be non-negative";
  }
  if (config.max_cameras <= 0) {
    return "max_cameras must be positive";
  }
  if (config.ptp_monitor_interval_sec <= 0) {
    return "ptp_monitor_interval_sec must be positive";
  }
  if (config.action_clock_refresh_sec <= 0) {
    return "action_clock_refresh_sec must be positive";
  }
  if (config.action_time_enable != 0 &&
    (config.action_lead_ms <= 0 ||
    static_cast<double>(config.action_lead_ms) * config.frame_rate >= 1000.0))
  {
    return "scheduled action_lead_ms must be positive and shorter than one frame period";
  }
  if (config.ptp_loss_policy != "continue" && config.ptp_loss_policy != "stop") {
    return "ptp_loss_policy must be continue or stop";
  }
  if (config.scheduled_action_fallback != "immediate" &&
    config.scheduled_action_fallback != "fail")
  {
    return "scheduled_action_fallback must be immediate or fail";
  }
  if (config.ptp_strict_mode &&
    (!config.ptp_enable || config.camera_serials.size() < 2 ||
    config.ptp_loss_policy != "stop"))
  {
    return "ptp_strict_mode requires PTP, at least two serials, and ptp_loss_policy=stop";
  }
  if (config.image_encoding != "bayer_rggb8") {
    return "image_encoding must be bayer_rggb8";
  }
  if (std::any_of(
      config.camera_serials.begin(), config.camera_serials.end(),
      [](const std::string & serial) {return serial.empty();}))
  {
    return "camera_serials must not contain empty values";
  }
  const std::unordered_set<std::string> unique_serials(
    config.camera_serials.begin(), config.camera_serials.end());
  if (unique_serials.size() != config.camera_serials.size()) {
    return "camera_serials must not contain duplicates";
  }
  if (config.stable_identity_enable) {
    const size_t count = config.camera_serials.size();
    if (count == 0 || config.camera_names.size() != count ||
      config.camera_frame_ids.size() != count ||
      config.camera_calibration_urls.size() != count)
    {
      return "stable identity arrays must be non-empty and have identical lengths";
    }
    const std::unordered_set<std::string> unique_names(
      config.camera_names.begin(), config.camera_names.end());
    const std::unordered_set<std::string> unique_frames(
      config.camera_frame_ids.begin(), config.camera_frame_ids.end());
    if (unique_names.size() != count || unique_frames.size() != count) {
      return "camera names and frame IDs must be unique";
    }
    const auto invalid_name = [](const std::string & value) {
      return value.empty() || !std::all_of(
        value.begin(), value.end(), [](unsigned char c) {
          return std::isalnum(c) || c == '_';
        });
    };
    if (std::any_of(config.camera_names.begin(), config.camera_names.end(), invalid_name) ||
      std::any_of(config.camera_frame_ids.begin(), config.camera_frame_ids.end(), invalid_name))
    {
      return "camera names and frame IDs must use non-empty alphanumeric snake_case tokens";
    }
  }
  if (config.single_camera_mode &&
    (config.max_cameras != 1 || config.camera_serials.size() != 1))
  {
    return "single_camera_mode requires max_cameras=1 and exactly one camera serial";
  }
  return "";
}

std::string ptp_match_camera_serials(
  const std::vector<std::string> & configured_serials,
  const std::vector<std::string> & discovered_serials,
  int max_cameras,
  std::vector<int> & matched_indices)
{
  matched_indices.clear();
  if (configured_serials.empty()) {
    const int count = std::min(max_cameras, static_cast<int>(discovered_serials.size()));
    for (int i = 0; i < count; ++i) {
      matched_indices.push_back(i);
    }
    return "";
  }

  for (const std::string & wanted : configured_serials) {
    const auto it = std::find(discovered_serials.begin(), discovered_serials.end(), wanted);
    if (it == discovered_serials.end()) {
      matched_indices.clear();
      return "configured camera serial not discovered: " + wanted;
    }
    if (std::find(std::next(it), discovered_serials.end(), wanted) != discovered_serials.end()) {
      matched_indices.clear();
      return "duplicate discovered camera serial: " + wanted;
    }
    matched_indices.push_back(static_cast<int>(std::distance(discovered_serials.begin(), it)));
  }
  if (static_cast<int>(matched_indices.size()) > max_cameras) {
    matched_indices.clear();
    return "configured camera count exceeds max_cameras";
  }
  return "";
}

int run_ptp_action_preview(const PtpConfig & cfg_in, RosHooks * hooks)
{
  g_ptp_exit.store(false, std::memory_order_relaxed);
  const PtpConfig cfg = cfg_in;
  const int target_w = cfg.width;
  const int target_h = cfg.height;
  const float target_fps = cfg.frame_rate;
  const int ptp_wait_sec = cfg.ptp_wait_sec;
  const int max_cam = cfg.max_cameras;
  const int packet_size = cfg.packet_size;
  const float exposure_us = cfg.exposure_us;
  const float gain_db = cfg.gain_db;
  const unsigned action_device_key = cfg.action_device_key;
  const unsigned action_group_key = cfg.action_group_key;
  const unsigned action_group_mask = cfg.action_group_mask;
  const int action_ack_ms = cfg.action_ack_ms;
  const int action_time_enable = cfg.action_time_enable;
  const int action_lead_ms = cfg.action_lead_ms;
  const int action_clock_refresh_sec = cfg.action_clock_refresh_sec;
  const int frame_wait_ms = cfg.frame_wait_ms;
  const int stats_interval_sec = cfg.stats_interval_sec;
  const int run_sec = cfg.run_duration_sec;
  const char * stats_csv = cfg.stats_csv_path.c_str();
  const char * profile_csv = cfg.frame_profile_csv.c_str();

  std::string outDir = cfg.save_directory;
  mkdir(outDir.c_str(), 0755);

  const double frame_period_s = target_fps > 0.f ? 1.0 / target_fps : 1.0 / 30.0;

  if (MV_CC_Initialize() != MV_OK) {
    std::printf("MV_CC_Initialize failed\n");
    return 1;
  }

  MV_CC_DEVICE_INFO_LIST dev_list{};
  if (MV_CC_EnumDevices(MV_GIGE_DEVICE, &dev_list) != MV_OK || dev_list.nDeviceNum == 0) {
    std::printf("No GigE cameras found\n");
    MV_CC_Finalize();
    return 1;
  }

  std::vector<std::string> discovered_serials;
  discovered_serials.reserve(dev_list.nDeviceNum);
  for (unsigned u = 0; u < dev_list.nDeviceNum; ++u) {
    auto * info = dev_list.pDeviceInfo[u];
    const char * sn = reinterpret_cast<const char *>(
      info->SpecialInfo.stGigEInfo.chSerialNumber);
    discovered_serials.emplace_back(sn[0] ? sn : ("cam" + std::to_string(u)));
  }

  std::vector<int> device_indices;
  const std::string match_error = ptp_match_camera_serials(
    cfg.camera_serials, discovered_serials, max_cam, device_indices);
  if (!match_error.empty()) {
    std::printf("Camera identity error: %s\n", match_error.c_str());
    MV_CC_Finalize();
    return 1;
  }
  const int use_cam = static_cast<int>(device_indices.size());
  if (use_cam == 0) {
    std::printf("No matching GigE cameras (check camera_serials / discovery)\n");
    MV_CC_Finalize();
    return 1;
  }

  std::printf("=== PTP + Action Command Live Preview ===\n");
  std::printf("Capture: %dx%d  |  Action rate: %.1f Hz\n", target_w, target_h, target_fps);
  std::printf(
    "Timing: FRAME_WAIT_MS=%d  ACTION_ACK_MS=%d  EXPOSURE_US=%.0f (%.2f ms)  GAIN_DB=%.1f  RUN_SEC=%d\n",
    frame_wait_ms, action_ack_ms, exposure_us, exposure_us / 1000.f, gain_db, run_sec);
  std::printf(
    "Action keys: device=%u group=%u mask=%u\n",
    action_device_key, action_group_key, action_group_mask);
  if (stats_csv[0] != '\0') {
    std::printf("Stats CSV: %s\n", stats_csv);
  }
  if (profile_csv[0] != '\0') {
    std::printf("Frame profile CSV: %s\n", profile_csv);
  }
  std::printf("Found %u GigE camera(s), using %d\n\n", dev_list.nDeviceNum, use_cam);

  std::printf("%-4s  %-20s  %s\n", "Idx", "Serial", "Model / IP");
  std::printf("----  --------------------  ---------------------------------\n");

  std::vector<Camera> cams(use_cam);
  int opened = 0;

  for (int di = 0; di < use_cam; ++di) {
    const int i = di;
    auto * info = dev_list.pDeviceInfo[device_indices[di]];
    Camera & C = cams[i];
    C.idx = i;
    C.cap_w = target_w;
    C.cap_h = target_h;
    C.ip = IpString(info->SpecialInfo.stGigEInfo.nCurrentIp);

    {
      const char * sn = reinterpret_cast<const char *>(
        info->SpecialInfo.stGigEInfo.chSerialNumber);
      C.serial = sn[0] ? sn : ("cam" + std::to_string(i));
    }

    std::printf(
      "[%d]   %-20s  %-30s  %s\n", i, C.serial.c_str(),
      info->SpecialInfo.stGigEInfo.chModelName, C.ip.c_str());

    if (MV_CC_CreateHandle(&C.handle, info) != MV_OK ||
      MV_CC_OpenDevice(C.handle) != MV_OK)
    {
      std::printf("  open failed\n");
      break;
    }

    MVCC_STRINGVALUE sv{};
    if (MV_CC_GetStringValue(C.handle, "DeviceSerialNumber", &sv) == MV_OK &&
      sv.chCurValue[0] != '\0')
    {
      C.serial = sv.chCurValue;
    }

    opened = i + 1;

    const int pkt = MV_CC_GetOptimalPacketSize(C.handle);
    if (packet_size > 0) {
      SetInt(C.handle, "GevSCPSPacketSize", packet_size);
    } else if (pkt > 0) {
      SetInt(C.handle, "GevSCPSPacketSize", pkt);
    }
    ConfigureTransportDelay(
      C.handle, i, cfg.inter_packet_delay_us,
      cfg.frame_transmission_delay_step_us);

    SetInt(C.handle, "Width", target_w);
    SetInt(C.handle, "Height", target_h);
    SetEnumStr(C.handle, "PixelFormat", "BayerRG8");
    SetEnumStr(C.handle, "ExposureAuto", "Off");
    SetEnumStr(C.handle, "GainAuto", "Off");
    SetFloat(C.handle, "ExposureTime", exposure_us);
    SetFloat(C.handle, "Gain", gain_db);
    C.exposure_time_readback_us = GetFloat(C.handle, "ExposureTime");
    C.gain_readback_db = GetFloat(C.handle, "Gain");
    std::printf(
      "  configured readback: exposure=%.1f us gain=%.2f dB\n",
      C.exposure_time_readback_us, C.gain_readback_db);
    EnableFrameMetadataChunks(C.handle);
    SetBool(C.handle, "AcquisitionFrameRateEnable", false);
  }

  if (opened == 0) {
    MV_CC_Finalize();
    return 1;
  }

  std::printf("\n--- Phase 1: enable GevIEEE1588 (PTP) ---\n");
  if (cfg.ptp_enable) {
    for (int i = 0; i < opened; ++i) {
      SetBool(cams[i].handle, "GevIEEE1588", true);
    }
  }

  std::printf("--- Phase 2: wait up to %d s for PTP convergence ---\n", ptp_wait_sec);
  int master_count = 0;
  int slave_count = 0;
  void * ptp_master_handle = nullptr;
  const double ptp_deadline = NowSec() + ptp_wait_sec;
  do {
    master_count = 0;
    slave_count = 0;
    ptp_master_handle = nullptr;
    for (int i = 0; i < opened; ++i) {
      cams[i].ptp_status = PtpStatusString(cams[i].handle);
      cams[i].ptp_locked.store(
        cams[i].ptp_status == "Master" || cams[i].ptp_status == "Slave",
        std::memory_order_release);
      if (cams[i].ptp_status.find("Master") != std::string::npos) {
        master_count++;
        ptp_master_handle = cams[i].handle;
      } else if (cams[i].ptp_status.find("Slave") != std::string::npos) {
        slave_count++;
      }
    }
    if (master_count == 1 && slave_count == opened - 1) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  } while (NowSec() < ptp_deadline);

  for (int i = 0; i < opened; ++i) {
    std::printf(
      "  %s  GevIEEE1588Status=%s\n", cams[i].ip.c_str(),
      cams[i].ptp_status.c_str());
  }
  std::printf(
    "PTP topology: %d Master, %d Slave (expect 1 + %d)\n",
    master_count, slave_count, opened - 1);
  const bool topology_ready = master_count == 1 && slave_count == opened - 1;
  if (cfg.ptp_strict_mode && !topology_ready) {
    std::printf("FATAL strict PTP topology gate failed; cameras will not be armed\n");
    for (int i = 0; i < opened; ++i) {
      MV_CC_CloseDevice(cams[i].handle);
      MV_CC_DestroyHandle(cams[i].handle);
      cams[i].handle = nullptr;
    }
    MV_CC_Finalize();
    return 1;
  }

  uint64_t ptp_reference_ns = 0;
  uint64_t host_reference_ns = 0;
  uint64_t calibration_round_trip_ns = 0;
  if (action_time_enable != 0 && ptp_master_handle) {
    if (CalibratePtpTimestampMapping(
        ptp_master_handle, ptp_reference_ns, host_reference_ns,
        calibration_round_trip_ns))
    {
      std::printf(
        "Scheduled Action clock mapping calibrated before streaming "
        "(best GVCP round trip %.3f ms)\n",
        calibration_round_trip_ns / 1e6);
    } else if (cfg.scheduled_action_fallback == "fail") {
      std::printf("FATAL scheduled Action clock calibration failed\n");
      for (int i = 0; i < opened; ++i) {
        MV_CC_CloseDevice(cams[i].handle);
        MV_CC_DestroyHandle(cams[i].handle);
        cams[i].handle = nullptr;
      }
      MV_CC_Finalize();
      return 1;
    } else {
      std::printf(
        "WARN scheduled Action clock calibration failed; using immediate Action\n");
    }
  }

  std::printf("\n--- Phase 3: TriggerMode=On, TriggerSource=Action1 ---\n");
  for (int i = 0; i < opened; ++i) {
    SetEnumStr(cams[i].handle, "TriggerMode", "On");
    SetEnumStr(cams[i].handle, "TriggerSource", "Action1");
    SetInt(cams[i].handle, "ActionDeviceKey", action_device_key);
    SetInt(cams[i].handle, "ActionGroupKey", action_group_key);
    SetInt(cams[i].handle, "ActionGroupMask", action_group_mask);
  }

  std::vector<pthread_t> threads(opened);
  std::vector<GrabArg> gargs(opened);

  PerfState perf;
  FrameProfileWriter profiler;
  profiler.Open(profile_csv);

  std::ofstream csv;
  if (stats_csv[0] != '\0') {
    csv.open(stats_csv);
    csv << "burst,spread_us,all_got,action_to_buffer_ms,action_ok,ack_count,"
      "min_frame_num,max_frame_num\n";
  }

  ActionContext actx;
  actx.cams = &cams;
  actx.opened = opened;
  actx.frame_period_s = frame_period_s;
  actx.action_device_key = action_device_key;
  actx.action_group_key = action_group_key;
  actx.action_group_mask = action_group_mask;
  actx.action_ack_ms = action_ack_ms;
  actx.action_time_enable = action_time_enable;
  actx.action_lead_ms = action_lead_ms;
  actx.scheduled_action_required = cfg.scheduled_action_fallback == "fail";
  actx.display_enable = cfg.display_enable;
  actx.ptp_master_handle = ptp_master_handle;
  if (ptp_reference_ns != 0 &&
    ptp_reference_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) &&
    host_reference_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
  {
    actx.ptp_host_offset_ns.store(
      static_cast<int64_t>(ptp_reference_ns) -
      static_cast<int64_t>(host_reference_ns),
      std::memory_order_release);
  }
  actx.perf = &perf;
  actx.profiler = &profiler;
  actx.publish_queue = std::make_shared<BurstFrameQueue>(static_cast<size_t>(opened));
  actx.consumed_host_count.resize(static_cast<size_t>(opened));
  SnapshotCounts(cams, opened, actx.consumed_host_count);

  for (int i = 0; i < opened; ++i) {
    if (MV_CC_StartGrabbing(cams[i].handle) != MV_OK) {
      std::printf("StartGrabbing failed on %s\n", cams[i].ip.c_str());
      MV_CC_Finalize();
      return 1;
    }
    gargs[i] = {&cams[i], &actx};
    pthread_create(&threads[i], nullptr, GrabThread, &gargs[i]);
    std::printf("[cam %d] %s ready\n", i, cams[i].serial.c_str());
  }

  std::printf("\n--- Phase 4: warm-up action bursts ---\n");
  std::vector<MV_ACTION_CMD_RESULT> ack_results(opened);
  for (int w = 0; w < 30; ++w) {
    IssueActionCommand(
      action_device_key, action_group_key, action_group_mask,
      action_ack_ms, false, 0, ack_results);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  // Warm-up frames must never cross the acquisition-session boundary.
  actx.publish_queue->reset();

  const std::string WIN = "PtpActionPreview";
  if (cfg.display_enable) {
    cv::namedWindow(WIN, cv::WINDOW_NORMAL);
  }
  std::printf("\nPreview started.");
  if (cfg.display_enable) {
    std::printf(" Click window, then: r=record  s=stop  q=quit");
  }
  std::printf("\n");
  std::printf("Perf stats printed every %d s (STATS_INTERVAL_SEC)\n", stats_interval_sec);
  if (run_sec > 0) {
    std::printf("Auto-quit in %d s (RUN_SEC)\n", run_sec);
  }
  if (cfg.record_enable) {
    std::printf("record_enable=true — starting recording -> %s\n", outDir.c_str());
    ptp_start_recording(cams, opened, outDir);
  }
  std::printf("\n");

  std::thread action_thread(ActionThreadMain, &actx);

  if (hooks && hooks->on_session_started) {
    AcquisitionSession session{};
    session.cams = &cams;
    session.opened = opened;
    session.perf = &perf;
    session.actx = &actx;
    session.save_directory = outDir;
    hooks->on_session_started(session);
  }

  double t_last_ptp = NowSec();
  double t_last_clock_mapping = t_last_ptp;
  double t_last_stats = NowSec();
  double t_start = NowSec();
  bool quit = false;

  while (!quit) {
    if (ptp_should_exit(hooks)) {
      quit = true;
    }

    if (hooks && hooks->request_reset_statistics.exchange(false)) {
      ptp_reset_statistics(perf);
      actx.publish_queue->reset_statistics();
    }

    if (hooks && hooks->request_start_recording.exchange(false)) {
      std::printf("\nStarting recording -> %s\n", outDir.c_str());
      ptp_start_recording(cams, opened, outDir);
    }
    if (hooks && hooks->request_stop_recording.exchange(false)) {
      std::printf("\nStopping recording...\n");
      ptp_stop_recording(cams, opened);
    }

    const double t_now = NowSec();

    PollPendingBursts(actx, frame_wait_ms, csv, hooks);

    if (t_now - t_last_ptp >= cfg.ptp_monitor_interval_sec) {
      t_last_ptp = t_now;
      UpdatePtpStatus(cams, opened);
      master_count = 0;
      slave_count = 0;
      for (int i = 0; i < opened; ++i) {
        if (cams[i].ptp_status.find("Master") != std::string::npos) {
          master_count++;
          ptp_master_handle = cams[i].handle;
        } else if (cams[i].ptp_status.find("Slave") != std::string::npos) {
          slave_count++;
        }
      }
      if (cfg.ptp_enable && cfg.ptp_loss_policy == "stop" &&
        (master_count != 1 || slave_count != opened - 1))
      {
        std::printf(
          "FATAL PTP topology lost (%d Master, %d Slave); stopping triggers\n",
          master_count, slave_count);
        g_ptp_exit.store(true, std::memory_order_relaxed);
      }
    }

    if (t_now - t_last_stats >= stats_interval_sec) {
      t_last_stats = t_now;
      const double elapsed = t_now - t_start;
      std::printf("[stats t=%.0fs]\n", elapsed);
      std::vector<double> spread_ok, burst_ms;
      uint64_t bursts = 0, bursts_ok = 0;
      double eff_fps = 0, action_fps = 0;
      {
        std::lock_guard<std::mutex> lk(perf.mtx);
        spread_ok = perf.spread_us_ok;
        burst_ms = perf.action_to_buffer_ms;
        bursts = perf.bursts;
        bursts_ok = perf.bursts_ok;
        eff_fps = perf.effective_fps;
        action_fps = perf.action_fps;
      }
      std::printf(
        "  action=%.1f fps  eff=%.1f fps  bursts=%llu ok=%.1f%% "
        "spread_p50=%.2f us act_buf_p50=%.2f ms  host_skew=%llu\n",
        action_fps, eff_fps,
        static_cast<unsigned long long>(bursts),
        bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0,
        ptp_percentile(spread_ok, 0.50),
        ptp_percentile(burst_ms, 0.50),
        static_cast<unsigned long long>(ptp_host_count_skew(cams, opened)));
      for (int i = 0; i < opened; ++i) {
        double fps = 0;
        const BurstQueueStatistics queue_stats = actx.publish_queue->statistics();
        {
          std::lock_guard<std::mutex> lk(cams[i].displayMtx);
          fps = cams[i].fps;
        }
        std::printf(
          "  cam[%d] %s  %.1f fps\n", i, cams[i].serial.c_str(), fps);
        if (i == 0) {
          std::printf(
            "  publish_queue depth=%zu incomplete_drop=%llu complete_drop=%llu "
            "late=%llu duplicate=%llu\n",
            queue_stats.depth,
            static_cast<unsigned long long>(queue_stats.dropped_incomplete),
            static_cast<unsigned long long>(queue_stats.dropped_complete),
            static_cast<unsigned long long>(queue_stats.late_frames),
            static_cast<unsigned long long>(queue_stats.duplicate_frames));
        }
      }
    }

    uint64_t actions_sent = 0, action_fail = 0;
    double action_fps = 0;
    {
      std::lock_guard<std::mutex> lk(perf.mtx);
      actions_sent = perf.actions_sent;
      action_fail = perf.action_fail;
      action_fps = perf.action_fps;
    }
    const std::string perfLine = BuildPerfLine(perf, target_fps);
    const std::string status = BuildStatusLine(
      master_count, slave_count,
      action_fps, actions_sent, action_fail);
    if (cfg.display_enable) {
      cv::Mat mosaic = BuildMosaic(cams, opened, status, perfLine);
      cv::imshow(WIN, mosaic);
    }

    int key = -1;
    if (cfg.display_enable) {
      key = cv::waitKey(16) & 0xFF;
    } else {
      // The ROS hook publishes only a new capture_sequence. Sleeping here
      // consumes the remaining budget after seven image publications at
      // 60 Hz, so yield without imposing a fixed delay.
      std::this_thread::yield();
    }

    if (hooks && hooks->on_main_loop_tick) {
      MainLoopSnapshot snap{};
      snap.cams = &cams;
      snap.opened = opened;
      snap.perf = &perf;
      snap.actx = &actx;
      snap.master_count = master_count;
      snap.slave_count = slave_count;
      snap.target_fps = target_fps;
      snap.t_now = t_now;
      hooks->on_main_loop_tick(snap);
    }

    if (action_time_enable != 0 && ptp_master_handle &&
      t_now - t_last_clock_mapping >= action_clock_refresh_sec)
    {
      t_last_clock_mapping = t_now;
      uint64_t refreshed_ptp_ns = 0;
      uint64_t refreshed_host_ns = 0;
      uint64_t refreshed_rtt_ns = 0;
      if (CalibratePtpTimestampMapping(
          ptp_master_handle, refreshed_ptp_ns, refreshed_host_ns, refreshed_rtt_ns) &&
        refreshed_ptp_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) &&
        refreshed_host_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
      {
        actx.ptp_host_offset_ns.store(
          static_cast<int64_t>(refreshed_ptp_ns) - static_cast<int64_t>(refreshed_host_ns),
          std::memory_order_release);
      } else {
        std::printf("WARN scheduled Action clock refresh failed; retaining previous mapping\n");
      }
    }

    if (key == 'r' || key == 'R') {
      std::printf("\nStarting recording -> %s\n", outDir.c_str());
      ptp_start_recording(cams, opened, outDir);
    } else if (key == 's' || key == 'S') {
      std::printf("\nStopping recording...\n");
      ptp_stop_recording(cams, opened);
    } else if (key == 'q' || key == 'Q' || key == 27) {
      std::printf("\nQuitting...\n");
      quit = true;
    }

    if (run_sec > 0 && (t_now - t_start) >= run_sec) {
      std::printf("\nRUN_SEC=%d reached, exiting...\n", run_sec);
      quit = true;
    }
  }

  g_ptp_exit = true;
  action_thread.join();
  PollPendingBursts(actx, frame_wait_ms, csv, hooks);
  ptp_stop_recording(cams, opened);
  for (int i = 0; i < opened; ++i) {
    pthread_join(threads[i], nullptr);
  }
  if (hooks && hooks->on_session_stopping) {
    hooks->on_session_stopping();
  }

  PrintPerfSummary(perf, cams, opened, NowSec() - t_start);

  for (int i = 0; i < opened; ++i) {
    MV_CC_StopGrabbing(cams[i].handle);
    MV_CC_CloseDevice(cams[i].handle);
    MV_CC_DestroyHandle(cams[i].handle);
  }

  if (cfg.display_enable) {
    cv::destroyAllWindows();
  }
  MV_CC_Finalize();
  std::printf("done\n");
  return 0;
}

}  // namespace hik_camera
