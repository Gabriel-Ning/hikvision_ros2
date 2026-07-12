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
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <fstream>
#include <sys/stat.h>
#include <thread>

namespace hik_camera
{

static constexpr int GRAB_TIMEOUT_MS = 1000;
static constexpr size_t MAX_PENDING_BURSTS = 512;
static constexpr size_t PERF_SAMPLE_MAX = 10000;
static constexpr double PTP_CHECK_INTERVAL_S = 30.0;

std::atomic<bool> g_ptp_exit{false};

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

static int EnvInt(const char* name, int default_val)
{
    const char* v = std::getenv(name);
    return v ? std::atoi(v) : default_val;
}

static float EnvFloat(const char* name, float default_val)
{
    const char* v = std::getenv(name);
    return v ? static_cast<float>(std::atof(v)) : default_val;
}

static const char* EnvStr(const char* name, const char* default_val)
{
    const char* v = std::getenv(name);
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

static uint64_t DevTimestampNs(const MV_FRAME_OUT_INFO_EX& info)
{
    return (static_cast<uint64_t>(info.nDevTimeStampHigh) << 32) |
           static_cast<uint64_t>(info.nDevTimeStampLow);
}

static std::string IpString(unsigned ip)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u",
                  (ip >> 24) & 0xff, (ip >> 16) & 0xff,
                  (ip >> 8) & 0xff, ip & 0xff);
    return buf;
}

static bool SetInt(void* h, const char* key, int64_t val, bool quiet = false)
{
    const int r = MV_CC_SetIntValueEx(h, key, val);
    if (!quiet && r != MV_OK)
        std::printf("  warn SetInt(%s) [0x%x]\n", key, r);
    return r == MV_OK;
}

static bool SetBool(void* h, const char* key, bool val, bool quiet = false)
{
    const int r = MV_CC_SetBoolValue(h, key, val);
    if (!quiet && r != MV_OK)
        std::printf("  warn SetBool(%s) [0x%x]\n", key, r);
    return r == MV_OK;
}

static bool SetFloat(void* h, const char* key, float val, bool quiet = false)
{
    const int r = MV_CC_SetFloatValue(h, key, val);
    if (!quiet && r != MV_OK)
        std::printf("  warn SetFloat(%s, %.3f) [0x%x]\n", key, val, r);
    return r == MV_OK;
}

static bool SetEnumStr(void* h, const char* key, const char* val, bool quiet = false)
{
    const int r = MV_CC_SetEnumValueByString(h, key, val);
    if (!quiet && r != MV_OK)
        std::printf("  warn SetEnum(%s=%s) [0x%x]\n", key, val, r);
    return r == MV_OK;
}

static std::string PtpStatusString(void* h)
{
    MVCC_ENUMVALUE ev{};
    if (MV_CC_GetEnumValue(h, "GevIEEE1588Status", &ev) != MV_OK)
        return "unknown";
    MVCC_ENUMENTRY entry{};
    entry.nValue = ev.nCurValue;
    if (MV_CC_GetEnumEntrySymbolic(h, "GevIEEE1588Status", &entry) == MV_OK)
        return entry.chSymbolic;
    return std::to_string(ev.nCurValue);
}

static bool WaitForPtpReady(void* handle, int timeout_sec)
{
    const double t_end = NowSec() + timeout_sec;
    while (NowSec() < t_end)
    {
        const std::string st = PtpStatusString(handle);
        if (st.find("Master") != std::string::npos || st.find("Slave") != std::string::npos)
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return false;
}

static bool LatchPtpTimestamp(void* handle, int64_t& ts_out)
{
    if (MV_CC_SetCommandValue(handle, "GevTimestampControlLatch") != MV_OK)
        return false;
    MVCC_INTVALUE_EX iv{};
    if (MV_CC_GetIntValueEx(handle, "GevTimestampValue", &iv) != MV_OK)
        return false;
    ts_out = iv.nCurValue;
    return true;
}

static bool IssueActionCommand(unsigned device_key,
                               unsigned group_key,
                               unsigned group_mask,
                               int ack_timeout_ms,
                               bool action_time_enable,
                               int64_t action_time_ns,
                               std::vector<MV_ACTION_CMD_RESULT>& results)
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
    if (r != MV_OK)
        return false;

    results.resize(result_list.nNumResults);
    return true;
}

class FrameProfileWriter
{
public:
    void Open(const char* path)
    {
        if (!path || path[0] == '\0')
            return;
        std::lock_guard<std::mutex> lk(mtx_);
        if (out_.is_open())
            out_.close();
        out_.open(path);
        if (out_.is_open())
        {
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

    void WriteRow(int cam_id, uint64_t frame_num, uint64_t dev_ts_ns,
                  double action_sec, double t_buffer, double t_release,
                  double t_convert, double t_resize, double t_display)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!out_.is_open())
            return;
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

static void RecordFrameTiming(Camera& cam, uint64_t host_count, double host_buffer_sec,
                              uint64_t dev_ts_ns, uint64_t dev_frame_num)
{
    FrameTimingEntry& e = cam.frame_hist[host_count % Camera::kFrameHistSize];
    e.host_count = host_count;
    e.host_buffer_sec = host_buffer_sec;
    e.dev_ts_ns = dev_ts_ns;
    e.dev_frame_num = dev_frame_num;
}

static bool LookupFrameTiming(const Camera& cam, uint64_t host_count,
                              FrameTimingEntry& out)
{
    if (cam.frame_count < host_count)
        return false;
    const FrameTimingEntry& e = cam.frame_hist[host_count % Camera::kFrameHistSize];
    if (e.host_count != host_count)
        return false;
    out = e;
    return true;
}

static uint64_t EffectiveWantCount(uint64_t prev_count, uint64_t consumed_through)
{
    uint64_t want = prev_count + 1;
    if (want <= consumed_through)
        want = consumed_through + 1;
    return want;
}

static void AdvanceConsumedForBurst(const std::vector<uint64_t>& prev_counts,
                                    std::vector<uint64_t>& consumed, int opened)
{
    for (int i = 0; i < opened; ++i)
    {
        const uint64_t prev = i < static_cast<int>(prev_counts.size())
            ? prev_counts[i] : 0;
        const uint64_t through = i < static_cast<int>(consumed.size())
            ? consumed[i] : 0;
        const uint64_t want = EffectiveWantCount(prev, through);
        if (i >= static_cast<int>(consumed.size()))
            consumed.resize(static_cast<size_t>(i) + 1, 0);
        consumed[i] = want;
    }
}

static void PushPerfSample(std::vector<double>& samples, double value)
{
    samples.push_back(value);
    if (samples.size() > PERF_SAMPLE_MAX)
    {
        const size_t drop = samples.size() - PERF_SAMPLE_MAX;
        samples.erase(samples.begin(),
                      samples.begin() + static_cast<std::ptrdiff_t>(drop));
    }
}

uint64_t ptp_host_count_skew(std::vector<Camera>& cams, int opened)
{
    if (opened <= 1)
        return 0;
    uint64_t mn = UINT64_MAX, mx = 0;
    for (int i = 0; i < opened; ++i)
    {
        std::lock_guard<std::mutex> lk(cams[i].timingMtx);
        mn = std::min(mn, cams[i].frame_count);
        mx = std::max(mx, cams[i].frame_count);
    }
    return mx - mn;
}

static void SnapshotCounts(std::vector<Camera>& cams, int opened,
                           std::vector<uint64_t>& counts)
{
    counts.resize(opened);
    for (int i = 0; i < opened; ++i)
    {
        std::lock_guard<std::mutex> lk(cams[i].timingMtx);
        counts[i] = cams[i].frame_count;
    }
}

static void MaybeResyncConsumed(ActionContext& actx)
{
    const uint64_t skew = ptp_host_count_skew(*actx.cams, actx.opened);
    if (skew <= 2)
        return;
    std::vector<uint64_t> counts;
    SnapshotCounts(*actx.cams, actx.opened, counts);
    std::lock_guard<std::mutex> lk(actx.pending_mtx);
    for (int i = 0; i < actx.opened; ++i)
    {
        if (i < static_cast<int>(counts.size()))
            actx.consumed_host_count[i] = counts[i];
    }
    std::printf("  WARN host frame_count skew=%llu — resynced consumed_host_count\n",
                static_cast<unsigned long long>(skew));
}

static double FindActionTimestamp(ActionContext& actx, int cam_idx, uint64_t host_frame_count)
{
    std::lock_guard<std::mutex> lk(actx.pending_mtx);
    uint64_t through = cam_idx < static_cast<int>(actx.consumed_host_count.size())
        ? actx.consumed_host_count[cam_idx] : 0;
    for (const auto& burst : actx.pending)
    {
        if (cam_idx >= static_cast<int>(burst.prev_counts.size()))
            continue;
        const uint64_t want = EffectiveWantCount(burst.prev_counts[cam_idx], through);
        if (host_frame_count == want)
            return burst.action_sec;
        through = want;
    }
    return 0.0;
}

static bool TryMeasureBurst(std::vector<Camera>& cams, int opened,
                            const std::vector<uint64_t>& prev_counts,
                            const std::vector<uint64_t>& consumed_through,
                            std::vector<uint64_t>& want_counts,
                            std::vector<uint64_t>& dev_ts,
                            std::vector<uint64_t>& host_ts,
                            std::vector<uint64_t>& frame_nums,
                            bool& all_got)
{
    dev_ts.assign(opened, 0);
    host_ts.assign(opened, 0);
    frame_nums.assign(opened, 0);
    want_counts.assign(opened, 0);
    all_got = true;

    for (int i = 0; i < opened; ++i)
    {
        const uint64_t consumed = i < static_cast<int>(consumed_through.size())
            ? consumed_through[i] : 0;
        const uint64_t want = EffectiveWantCount(prev_counts[i], consumed);
        want_counts[i] = want;

        FrameTimingEntry entry{};
        {
            std::lock_guard<std::mutex> lk(cams[i].timingMtx);
            if (!LookupFrameTiming(cams[i], want, entry))
            {
                all_got = false;
                return false;
            }
        }
        dev_ts[i] = entry.dev_ts_ns;
        host_ts[i] = static_cast<uint64_t>(entry.host_buffer_sec * 1e9);
        frame_nums[i] = entry.dev_frame_num;
    }
    for (int i = 1; i < opened; ++i)
    {
        if (frame_nums[i] != frame_nums[0])
        {
            all_got = false;
            return false;
        }
    }
    return true;
}

static double ActionToBufferMs(double action_sec, const std::vector<uint64_t>& host_ts_ns,
                               int opened, bool all_got)
{
    if (!all_got || action_sec <= 0 || host_ts_ns.empty())
        return -1.0;
    uint64_t max_ns = 0;
    for (int i = 0; i < opened; ++i)
        max_ns = std::max(max_ns, host_ts_ns[i]);
    return MsBetween(action_sec, max_ns / 1e9);
}

static void RecordBurst(PerfState& perf, std::vector<Camera>& cams, int opened,
                        const std::vector<uint64_t>& dev_ts, bool all_got,
                        double spread_us, double action_to_buffer_ms);

static double SpreadUs(const std::vector<uint64_t>& ts, int opened, bool all_got);

static void PollPendingBursts(ActionContext& actx, int frame_wait_ms,
                              std::ofstream& csv, RosHooks* hooks)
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
    for (auto& burst : work)
    {
        std::vector<uint64_t> want_counts;
        std::vector<uint64_t> dev_ts;
        std::vector<uint64_t> host_ts;
        std::vector<uint64_t> frame_nums;
        bool all_got = false;
        const bool ready = TryMeasureBurst(*actx.cams, actx.opened, burst.prev_counts,
                                           consumed, want_counts, dev_ts, host_ts,
                                           frame_nums, all_got);
        const double age_s = now - burst.action_sec;

        if (!ready && age_s < max_age_s)
        {
            keep.push_back(std::move(burst));
            continue;
        }

        if (all_got)
        {
            for (int i = 0; i < actx.opened; ++i)
                consumed[i] = want_counts[i];
        }
        else
        {
            // Miss or timeout: advance FIFO slot so later bursts are not stuck.
            AdvanceConsumedForBurst(burst.prev_counts, consumed, actx.opened);
        }

        const double action_to_buffer_ms =
            ActionToBufferMs(burst.action_sec, host_ts, actx.opened, all_got);
        const double spread = SpreadUs(dev_ts, actx.opened, all_got);
        RecordBurst(*actx.perf, *actx.cams, actx.opened, dev_ts, all_got,
                    spread, action_to_buffer_ms);

        if (hooks && hooks->on_burst)
        {
            uint64_t fmin = frame_nums.empty() ? 0
                : *std::min_element(frame_nums.begin(), frame_nums.end());
            uint64_t fmax = frame_nums.empty() ? 0
                : *std::max_element(frame_nums.begin(), frame_nums.end());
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

        if (csv.is_open())
        {
            uint64_t fmin = frame_nums.empty() ? 0
                : *std::min_element(frame_nums.begin(), frame_nums.end());
            uint64_t fmax = frame_nums.empty() ? 0
                : *std::max_element(frame_nums.begin(), frame_nums.end());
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
        for (auto& b : keep)
            actx.pending.push_back(std::move(b));
    }
}

static void ActionThreadMain(ActionContext* actx)
{
    using clock = std::chrono::steady_clock;
    auto next_tp = clock::now();
    const auto period = std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(actx->frame_period_s));

    actx->ack_results.resize(static_cast<size_t>(actx->opened));
    actx->consumed_host_count.resize(static_cast<size_t>(actx->opened));
    SnapshotCounts(*actx->cams, actx->opened, actx->consumed_host_count);

    while (!g_ptp_exit.load(std::memory_order_relaxed))
    {
        next_tp += period;
        std::this_thread::sleep_until(next_tp);

        PendingBurst burst;
        SnapshotCounts(*actx->cams, actx->opened, burst.prev_counts);

        int64_t action_time_ns = 0;
        bool use_action_time = false;
        if (actx->action_time_enable != 0 && actx->ptp_master_handle &&
            LatchPtpTimestamp(actx->ptp_master_handle, action_time_ns))
        {
            action_time_ns += static_cast<int64_t>(actx->action_lead_ms) * 1000000LL;
            use_action_time = true;
        }

        burst.action_sec = NowSec();
        burst.action_ok = IssueActionCommand(actx->action_device_key,
                                             actx->action_group_key,
                                             actx->action_group_mask,
                                             actx->action_ack_ms,
                                             use_action_time, action_time_ns,
                                             actx->ack_results);
        burst.ack_count = actx->ack_results.size();

        {
            std::lock_guard<std::mutex> lk(actx->perf->mtx);
            actx->perf->actions_sent++;
            if (!burst.action_ok)
                actx->perf->action_fail++;
            actx->perf->action_times.push_back(burst.action_sec);
            while (!actx->perf->action_times.empty() &&
                   burst.action_sec - actx->perf->action_times.front() > 5.0)
                actx->perf->action_times.pop_front();
            if (actx->perf->action_times.size() >= 2)
            {
                actx->perf->action_fps =
                    static_cast<double>(actx->perf->action_times.size() - 1) /
                    (actx->perf->action_times.back() -
                     actx->perf->action_times.front());
            }
        }

        {
            std::lock_guard<std::mutex> lk(actx->pending_mtx);
            while (actx->pending.size() >= MAX_PENDING_BURSTS)
            {
                AdvanceConsumedForBurst(actx->pending.front().prev_counts,
                                        actx->consumed_host_count, actx->opened);
                actx->pending.pop_front();
            }
            actx->pending.push_back(std::move(burst));
        }
    }
}

static double SpreadUs(const std::vector<uint64_t>& ts, int opened, bool all_got)
{
    if (!all_got)
        return -1.0;
    std::vector<uint64_t> v;
    v.reserve(opened);
    for (int i = 0; i < opened; ++i)
        if (ts[i] != 0)
            v.push_back(ts[i]);
    if (v.size() < 2)
        return 0.0;
    const auto [mn, mx] = std::minmax_element(v.begin(), v.end());
    return static_cast<double>(*mx - *mn) / 1000.0;
}

static void UpdatePerCamDelta(std::vector<Camera>& cams, int opened,
                              const std::vector<uint64_t>& dev_ts, bool all_got)
{
    if (!all_got || dev_ts.empty())
        return;
    uint64_t min_ts = dev_ts[0];
    for (int i = 1; i < opened; ++i)
        if (dev_ts[i] != 0 && dev_ts[i] < min_ts)
            min_ts = dev_ts[i];
    for (int i = 0; i < opened; ++i)
    {
        std::lock_guard<std::mutex> lk(cams[i].timingMtx);
        cams[i].last_delta_us = dev_ts[i] != 0
            ? static_cast<int64_t>((dev_ts[i] - min_ts) / 1000)
            : -1;
    }
}

double ptp_percentile(std::vector<double> v, double p)
{
    if (v.empty())
        return 0.0;
    std::sort(v.begin(), v.end());
    const double idx = p * (v.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(idx));
    const size_t hi = static_cast<size_t>(std::ceil(idx));
    if (lo == hi)
        return v[lo];
    return v[lo] + (v[hi] - v[lo]) * (idx - lo);
}

static void PrintDistribution(const char* name, const std::vector<double>& samples)
{
    if (samples.empty())
    {
        std::printf("  %-28s  (no samples)\n", name);
        return;
    }
    double sum = 0, mn = samples[0], mx = samples[0];
    for (double x : samples)
    {
        sum += x;
        mn = std::min(mn, x);
        mx = std::max(mx, x);
    }
    const double mean = sum / samples.size();
    double var = 0;
    for (double x : samples)
        var += (x - mean) * (x - mean);
    const double stddev = samples.size() > 1 ? std::sqrt(var / (samples.size() - 1)) : 0.0;

    std::printf("  %-28s  n=%zu  min=%.2f  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f  mean=%.2f  std=%.2f\n",
                name, samples.size(), mn,
                ptp_percentile(samples, 0.50), ptp_percentile(samples, 0.95),
                ptp_percentile(samples, 0.99), mx, mean, stddev);
}

static void RecordBurst(PerfState& perf, std::vector<Camera>& cams, int opened,
                        const std::vector<uint64_t>& dev_ts, bool all_got,
                        double spread_us, double action_to_buffer_ms)
{
    UpdatePerCamDelta(cams, opened, dev_ts, all_got);

    std::lock_guard<std::mutex> lk(perf.mtx);
    perf.bursts++;
    if (spread_us >= 0)
        PushPerfSample(perf.spread_us_all, spread_us);
    perf.spread_us_last = spread_us;
    perf.action_to_buffer_ms_last = action_to_buffer_ms;
    if (action_to_buffer_ms > 0)
        PushPerfSample(perf.action_to_buffer_ms, action_to_buffer_ms);

    if (all_got)
    {
        perf.bursts_ok++;
        if (spread_us >= 0)
            PushPerfSample(perf.spread_us_ok, spread_us);
        perf.spread_us_p50 = ptp_percentile(perf.spread_us_ok, 0.50);
    }
    else
    {
        perf.bursts_miss++;
    }

    const double now = NowSec();
    perf.burst_times.push_back(now);
    while (!perf.burst_times.empty() && now - perf.burst_times.front() > 5.0)
        perf.burst_times.pop_front();
    if (perf.burst_times.size() >= 2)
    {
        perf.effective_fps = static_cast<double>(perf.burst_times.size() - 1) /
                             (perf.burst_times.back() - perf.burst_times.front());
    }
}

struct GrabArg
{
    Camera* cam;
    ActionContext* actx;
};

static void* GrabThread(void* arg)
{
    auto* ta = static_cast<GrabArg*>(arg);
    Camera* C = ta->cam;
    ActionContext* actx = ta->actx;

    MV_FRAME_OUT frame{};
    cv::Mat bayerMat(C->cap_h, C->cap_w, CV_8UC1);
    cv::Mat bgrMat;
    std::deque<double> tsBuf;

    while (!g_ptp_exit.load(std::memory_order_relaxed))
    {
        const int r = MV_CC_GetImageBuffer(C->handle, &frame, GRAB_TIMEOUT_MS);
        if (r != MV_OK)
        {
            std::lock_guard<std::mutex> lk(C->timingMtx);
            C->grab_failures++;
            continue;
        }

        // T1: host receives SDK buffer — latency measurement anchor.
        const double t_buffer = NowSec();

        const uint64_t dev_ts = DevTimestampNs(frame.stFrameInfo);
        const uint64_t frame_num = frame.stFrameInfo.nFrameNum;

        const uint32_t dataLen = frame.stFrameInfo.nFrameLenEx
                               ? frame.stFrameInfo.nFrameLenEx
                               : frame.stFrameInfo.nFrameLen;
        const size_t copyLen = std::min(static_cast<size_t>(dataLen),
                                        static_cast<size_t>(C->cap_w * C->cap_h));
        std::memcpy(bayerMat.data, frame.pBufAddr, copyLen);

        uint64_t host_frame_count = 0;
        {
            std::lock_guard<std::mutex> lk(C->timingMtx);
            C->frame_count++;
            host_frame_count = C->frame_count;
            C->last_host_buffer_sec = t_buffer;
            C->last_dev_ts_ns = dev_ts;
            C->last_frame_num = frame_num;
            RecordFrameTiming(*C, host_frame_count, t_buffer, dev_ts, frame_num);
        }

        MV_CC_FreeImageBuffer(C->handle, &frame);
        const double t_release = NowSec();

        cv::cvtColor(bayerMat, bgrMat, cv::COLOR_BayerRG2BGR);
        const double t_convert = NowSec();

        if (bgrMat.cols != PTP_DISPLAY_W || bgrMat.rows != PTP_DISPLAY_H)
            cv::resize(bgrMat, bgrMat, cv::Size(PTP_DISPLAY_W, PTP_DISPLAY_H));
        const double t_resize = NowSec();

        const double now_ms = NowMs();
        tsBuf.push_back(now_ms);
        while (!tsBuf.empty() && now_ms - tsBuf.front() > 1000.0)
            tsBuf.pop_front();

        {
            std::lock_guard<std::mutex> lk(C->displayMtx);
            bgrMat.copyTo(C->displayFrame);
            C->fps = static_cast<double>(tsBuf.size());
        }
        const double t_display = NowSec();

        if (actx->profiler && actx->profiler->IsOpen())
        {
            const double action_sec = FindActionTimestamp(*actx, C->idx, host_frame_count);
            actx->profiler->WriteRow(C->idx, frame_num, dev_ts, action_sec,
                                     t_buffer, t_release, t_convert, t_resize, t_display);
        }

        {
            std::lock_guard<std::mutex> lk(C->writerMtx);
            if (C->recording && C->writer.isOpened())
            {
                C->writer.write(bgrMat);
                C->framesRecorded++;
            }
        }
    }
    return nullptr;
}

static void PutShadowText(cv::Mat& img, const std::string& text,
                          cv::Point org, double scale, cv::Scalar colour,
                          int thickness = 1)
{
    cv::putText(img, text, org + cv::Point(1, 1), cv::FONT_HERSHEY_SIMPLEX,
                scale, {0, 0, 0}, thickness + 1, cv::LINE_AA);
    cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX,
                scale, colour, thickness, cv::LINE_AA);
}

static cv::Mat BuildMosaic(std::vector<Camera>& cams, int opened,
                           const std::string& statusLine,
                           const std::string& perfLine)
{
    const int n = opened;
    const int rows = (n + PTP_COLS - 1) / PTP_COLS;
    cv::Mat mosaic(rows * PTP_DISPLAY_H, PTP_COLS * PTP_DISPLAY_W, CV_8UC3, cv::Scalar(30, 30, 30));

    for (int i = 0; i < n; ++i)
    {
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
            if (!cams[i].displayFrame.empty())
                cams[i].displayFrame.copyTo(tile);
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

        if (tile.empty())
            tile = cv::Mat(PTP_DISPLAY_H, PTP_DISPLAY_W, CV_8UC3, cv::Scalar(20, 20, 20));

        tile.copyTo(mosaic(roi));

        PutShadowText(mosaic,
                      "#" + std::to_string(i) + "  " + cams[i].serial,
                      cv::Point(roi.x + 6, roi.y + 20), 0.45, {220, 220, 220});
        PutShadowText(mosaic,
                      cams[i].ip + "  " + cv::format("%.1f fps", fps),
                      cv::Point(roi.x + 6, roi.y + 40), 0.40, {100, 255, 100});
        PutShadowText(mosaic, "PTP: " + ptp,
                      cv::Point(roi.x + 6, roi.y + 58), 0.38, {180, 200, 255});
        if (delta_us >= 0)
        {
            PutShadowText(mosaic, cv::format("sync dT %+d us", static_cast<int>(delta_us)),
                          cv::Point(roi.x + 6, roi.y + 76), 0.38, {100, 220, 255});
        }

        if (rec)
        {
            cv::circle(mosaic, cv::Point(roi.x + PTP_DISPLAY_W - 18, roi.y + 18),
                       8, {0, 0, 220}, -1);
            PutShadowText(mosaic, "REC",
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

void ptp_start_recording(std::vector<Camera>& cams, int opened, const std::string& outDir)
{
    const int fourcc = cv::VideoWriter::fourcc('a', 'v', 'c', '1');
    for (int i = 0; i < opened; ++i)
    {
        Camera& C = cams[i];
        std::lock_guard<std::mutex> lk(C.writerMtx);
        if (C.recording)
            continue;
        C.filePath = outDir + "/cam_" + C.serial + ".mp4";
        C.writer.open(C.filePath, fourcc, PTP_RECORD_FPS, {PTP_DISPLAY_W, PTP_DISPLAY_H});
        if (C.writer.isOpened())
        {
            C.recording = true;
            C.framesRecorded = 0;
            std::printf("[cam %d] Recording -> %s\n", C.idx, C.filePath.c_str());
        }
        else
        {
            std::fprintf(stderr, "[cam %d] VideoWriter failed: %s\n",
                         C.idx, C.filePath.c_str());
        }
    }
}

void ptp_stop_recording(std::vector<Camera>& cams, int opened)
{
    for (int i = 0; i < opened; ++i)
    {
        Camera& C = cams[i];
        std::lock_guard<std::mutex> lk(C.writerMtx);
        if (!C.recording)
            continue;
        C.recording = false;
        C.writer.release();
        std::printf("[cam %d] Stopped. Frames recorded: %llu -> %s\n",
                    C.idx, static_cast<unsigned long long>(C.framesRecorded),
                    C.filePath.c_str());
    }
}

static void UpdatePtpStatus(std::vector<Camera>& cams, int opened)
{
    for (int i = 0; i < opened; ++i)
        cams[i].ptp_status = PtpStatusString(cams[i].handle);
}

static std::string BuildPerfLine(PerfState& perf, float target_fps)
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
    std::snprintf(buf, sizeof(buf),
                  "  SYNC spread: last=%.1f us  p50=%.1f us  |  act->buf=%.1f ms  |  "
                  "action=%.1f fps  eff=%.1f fps (target %.1f)  ok=%.1f%%",
                  spread_last, spread_p50, burst_ms, action_fps, eff_fps, target_fps, ok_rate);
    return buf;
}

static std::string BuildStatusLine(int master_count, int slave_count,
                                   float action_fps, uint64_t action_count,
                                   uint64_t action_fail)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "  PTP: %d Master + %d Slave  |  Action %.1f Hz (%llu sent, %llu fail)"
                  "  |  r=record  s=stop  q=quit",
                  master_count, slave_count, action_fps,
                  static_cast<unsigned long long>(action_count),
                  static_cast<unsigned long long>(action_fail));
    return buf;
}

static void PrintPerfSummary(PerfState& perf, std::vector<Camera>& cams, int opened,
                             double run_sec)
{
    std::vector<double> spread_all, spread_ok, burst_ms;
    uint64_t bursts = 0, bursts_ok = 0, bursts_miss = 0;
    uint64_t actions_sent = 0, action_fail = 0;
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
        action_fail = perf.action_fail;
        action_fps = perf.action_fps;
        eff_fps = perf.effective_fps;
    }

    std::printf("\n=== Performance summary (%.1f s) ===\n", run_sec);
    std::printf("  action commands sent      %llu (fail %llu)\n",
                static_cast<unsigned long long>(actions_sent),
                static_cast<unsigned long long>(action_fail));
    std::printf("  action send rate          %.2f Hz (rolling action_fps=%.1f)\n",
                run_sec > 0 ? static_cast<double>(actions_sent) / run_sec : 0.0,
                action_fps);
    std::printf("  measured bursts total     %llu\n",
                static_cast<unsigned long long>(bursts));
    std::printf("  bursts all cameras ok     %llu (%.2f%%)\n",
                static_cast<unsigned long long>(bursts_ok),
                bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0);
    std::printf("  bursts missed             %llu\n",
                static_cast<unsigned long long>(bursts_miss));
    std::printf("  effective frame rate      %.2f Hz (rolling eff_fps=%.1f)\n",
                run_sec > 0 ? static_cast<double>(bursts_ok) / run_sec : 0.0,
                eff_fps);
    std::printf("\n=== Inter-camera sync (device timestamp spread, microseconds) ===\n");
    PrintDistribution("spread_us (all bursts)", spread_all);
    PrintDistribution("spread_us (complete bursts)", spread_ok);
    PrintDistribution("action_to_buffer_ms (complete)", burst_ms);
    std::printf("\n=== Per-camera frame rate & errors ===\n");
    for (int i = 0; i < opened; ++i)
    {
        double fps = 0;
        uint64_t frames = 0, failures = 0;
        {
            std::lock_guard<std::mutex> lk(cams[i].displayMtx);
            fps = cams[i].fps;
        }
        {
            std::lock_guard<std::mutex> lk(cams[i].timingMtx);
            frames = cams[i].frame_count;
            failures = cams[i].grab_failures;
        }
        std::printf("  [%d] %-20s  fps=%.1f  frames=%llu  grab_fail=%llu\n",
                    i, cams[i].serial.c_str(), fps,
                    static_cast<unsigned long long>(frames),
                    static_cast<unsigned long long>(failures));
    }
}

#ifndef PTP_FRAME_PROFILING_DEFAULT
#define PTP_FRAME_PROFILING_DEFAULT 0
#endif

void ptp_reset_statistics(PerfState& perf)
{
    std::lock_guard<std::mutex> lk(perf.mtx);
    perf.bursts = 0;
    perf.bursts_ok = 0;
    perf.bursts_miss = 0;
    perf.actions_sent = 0;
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
    cfg.frame_wait_ms = EnvInt("FRAME_WAIT_MS", 200);
    cfg.stats_interval_sec = EnvInt("STATS_INTERVAL_SEC", 5);
    cfg.run_duration_sec = EnvInt("RUN_SEC", 0);
    cfg.stats_csv_path = EnvStr("STATS_CSV", "");
#if PTP_FRAME_PROFILING_DEFAULT
    const char* profile_csv_default = "/tmp/ptp_frame_profile.csv";
#else
    const char* profile_csv_default = "";
#endif
    cfg.frame_profile_csv = EnvStr("FRAME_PROFILE_CSV", profile_csv_default);
    cfg.save_directory = EnvStr("OUTPUT_DIR", "/tmp/rec");
    cfg.display_enable = EnvInt("DISPLAY_ENABLE", 1) != 0;
    cfg.record_enable = EnvInt("RECORD_ENABLE", 0) != 0;
    return cfg;
}

int run_ptp_action_preview(const PtpConfig& cfg_in, RosHooks* hooks)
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
    const int frame_wait_ms = cfg.frame_wait_ms;
    const int stats_interval_sec = cfg.stats_interval_sec;
    const int run_sec = cfg.run_duration_sec;
    const char* stats_csv = cfg.stats_csv_path.c_str();
    const char* profile_csv = cfg.frame_profile_csv.c_str();

    std::string outDir = cfg.save_directory;
    mkdir(outDir.c_str(), 0755);

    const double frame_period_s = target_fps > 0.f ? 1.0 / target_fps : 1.0 / 30.0;

    if (MV_CC_Initialize() != MV_OK)
    {
        std::printf("MV_CC_Initialize failed\n");
        return 1;
    }

    MV_CC_DEVICE_INFO_LIST dev_list{};
    if (MV_CC_EnumDevices(MV_GIGE_DEVICE, &dev_list) != MV_OK || dev_list.nDeviceNum == 0)
    {
        std::printf("No GigE cameras found\n");
        MV_CC_Finalize();
        return 1;
    }

    const int num_cam = std::min(max_cam, static_cast<int>(dev_list.nDeviceNum));
    std::vector<int> device_indices;
    device_indices.reserve(num_cam);
    for (unsigned u = 0; u < dev_list.nDeviceNum && static_cast<int>(device_indices.size()) < max_cam; ++u)
    {
        auto* info = dev_list.pDeviceInfo[u];
        const char* sn = reinterpret_cast<const char*>(
            info->SpecialInfo.stGigEInfo.chSerialNumber);
        const std::string serial = sn[0] ? sn : ("cam" + std::to_string(u));
        if (!cfg.camera_serials.empty())
        {
            const bool wanted = std::find(cfg.camera_serials.begin(),
                                          cfg.camera_serials.end(),
                                          serial) != cfg.camera_serials.end();
            if (!wanted)
                continue;
        }
        device_indices.push_back(static_cast<int>(u));
    }
    const int use_cam = static_cast<int>(device_indices.size());
    if (use_cam == 0)
    {
        std::printf("No matching GigE cameras (check camera_serials / discovery)\n");
        MV_CC_Finalize();
        return 1;
    }

    std::printf("=== PTP + Action Command Live Preview ===\n");
    std::printf("Capture: %dx%d  |  Action rate: %.1f Hz\n", target_w, target_h, target_fps);
    std::printf("Timing: FRAME_WAIT_MS=%d  ACTION_ACK_MS=%d  EXPOSURE_US=%.0f (%.2f ms)  GAIN_DB=%.1f  RUN_SEC=%d\n",
                frame_wait_ms, action_ack_ms, exposure_us, exposure_us / 1000.f, gain_db, run_sec);
    std::printf("Action keys: device=%u group=%u mask=%u\n",
                action_device_key, action_group_key, action_group_mask);
    if (stats_csv[0] != '\0')
        std::printf("Stats CSV: %s\n", stats_csv);
    if (profile_csv[0] != '\0')
        std::printf("Frame profile CSV: %s\n", profile_csv);
    std::printf("Found %u GigE camera(s), using %d\n\n", dev_list.nDeviceNum, use_cam);

    std::printf("%-4s  %-20s  %s\n", "Idx", "Serial", "Model / IP");
    std::printf("----  --------------------  ---------------------------------\n");

    std::vector<Camera> cams(use_cam);
    int opened = 0;

    for (int di = 0; di < use_cam; ++di)
    {
        const int i = di;
        auto* info = dev_list.pDeviceInfo[device_indices[di]];
        Camera& C = cams[i];
        C.idx = i;
        C.cap_w = target_w;
        C.cap_h = target_h;
        C.ip = IpString(info->SpecialInfo.stGigEInfo.nCurrentIp);

        {
            const char* sn = reinterpret_cast<const char*>(
                info->SpecialInfo.stGigEInfo.chSerialNumber);
            C.serial = sn[0] ? sn : ("cam" + std::to_string(i));
        }

        std::printf("[%d]   %-20s  %-30s  %s\n", i, C.serial.c_str(),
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
            C.serial = sv.chCurValue;

        opened = i + 1;

        const int pkt = MV_CC_GetOptimalPacketSize(C.handle);
        if (packet_size > 0)
            SetInt(C.handle, "GevSCPSPacketSize", packet_size);
        else if (pkt > 0)
            SetInt(C.handle, "GevSCPSPacketSize", pkt);

        SetInt(C.handle, "Width", target_w);
        SetInt(C.handle, "Height", target_h);
        SetEnumStr(C.handle, "PixelFormat", "BayerRG8");
        SetEnumStr(C.handle, "ExposureAuto", "Off");
        SetEnumStr(C.handle, "GainAuto", "Off");
        SetFloat(C.handle, "ExposureTime", exposure_us);
        SetFloat(C.handle, "Gain", gain_db);
        SetBool(C.handle, "AcquisitionFrameRateEnable", false);
    }

    if (opened == 0)
    {
        MV_CC_Finalize();
        return 1;
    }

    std::printf("\n--- Phase 1: enable GevIEEE1588 (PTP) ---\n");
    if (cfg.ptp_enable)
    {
        for (int i = 0; i < opened; ++i)
            SetBool(cams[i].handle, "GevIEEE1588", true);
    }

    std::printf("--- Phase 2: wait %d s for PTP convergence ---\n", ptp_wait_sec);
    std::this_thread::sleep_for(std::chrono::seconds(ptp_wait_sec));

    int master_count = 0;
    int slave_count = 0;
    void* ptp_master_handle = nullptr;
    for (int i = 0; i < opened; ++i)
    {
        if (!WaitForPtpReady(cams[i].handle, 1))
            std::printf("  WARN %s PTP not locked\n", cams[i].ip.c_str());
        cams[i].ptp_status = PtpStatusString(cams[i].handle);
        std::printf("  %s  GevIEEE1588Status=%s\n", cams[i].ip.c_str(),
                    cams[i].ptp_status.c_str());
        if (cams[i].ptp_status.find("Master") != std::string::npos)
        {
            master_count++;
            ptp_master_handle = cams[i].handle;
        }
        else if (cams[i].ptp_status.find("Slave") != std::string::npos)
            slave_count++;
    }
    std::printf("PTP topology: %d Master, %d Slave (expect 1 + %d)\n",
                master_count, slave_count, opened - 1);

    std::printf("\n--- Phase 3: TriggerMode=On, TriggerSource=Action1 ---\n");
    for (int i = 0; i < opened; ++i)
    {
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
    if (stats_csv[0] != '\0')
    {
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
    actx.ptp_master_handle = ptp_master_handle;
    actx.perf = &perf;
    actx.profiler = &profiler;
    actx.consumed_host_count.resize(static_cast<size_t>(opened));
    SnapshotCounts(cams, opened, actx.consumed_host_count);

    for (int i = 0; i < opened; ++i)
    {
        if (MV_CC_StartGrabbing(cams[i].handle) != MV_OK)
        {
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
    for (int w = 0; w < 30; ++w)
    {
        IssueActionCommand(action_device_key, action_group_key, action_group_mask,
                           action_ack_ms, false, 0, ack_results);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const std::string WIN = "PtpActionPreview";
    if (cfg.display_enable)
        cv::namedWindow(WIN, cv::WINDOW_NORMAL);
    std::printf("\nPreview started.");
    if (cfg.display_enable)
        std::printf(" Click window, then: r=record  s=stop  q=quit");
    std::printf("\n");
    std::printf("Perf stats printed every %d s (STATS_INTERVAL_SEC)\n", stats_interval_sec);
    if (run_sec > 0)
        std::printf("Auto-quit in %d s (RUN_SEC)\n", run_sec);
    if (cfg.record_enable)
    {
        std::printf("record_enable=true — starting recording -> %s\n", outDir.c_str());
        ptp_start_recording(cams, opened, outDir);
    }
    std::printf("\n");

    std::thread action_thread(ActionThreadMain, &actx);

    if (hooks && hooks->on_session_started)
    {
        AcquisitionSession session{};
        session.cams = &cams;
        session.opened = opened;
        session.perf = &perf;
        session.actx = &actx;
        session.save_directory = outDir;
        hooks->on_session_started(session);
    }

    double t_last_ptp = NowSec();
    double t_last_stats = NowSec();
    double t_start = NowSec();
    bool quit = false;

    while (!quit)
    {
        if (ptp_should_exit(hooks))
            quit = true;

        if (hooks && hooks->request_reset_statistics.exchange(false))
            ptp_reset_statistics(perf);

        if (hooks && hooks->request_start_recording.exchange(false))
        {
            std::printf("\nStarting recording -> %s\n", outDir.c_str());
            ptp_start_recording(cams, opened, outDir);
        }
        if (hooks && hooks->request_stop_recording.exchange(false))
        {
            std::printf("\nStopping recording...\n");
            ptp_stop_recording(cams, opened);
        }

        const double t_now = NowSec();

        PollPendingBursts(actx, frame_wait_ms, csv, hooks);

        if (t_now - t_last_ptp >= PTP_CHECK_INTERVAL_S)
        {
            t_last_ptp = t_now;
            UpdatePtpStatus(cams, opened);
            master_count = 0;
            slave_count = 0;
            for (int i = 0; i < opened; ++i)
            {
                if (cams[i].ptp_status.find("Master") != std::string::npos)
                    master_count++;
                else if (cams[i].ptp_status.find("Slave") != std::string::npos)
                    slave_count++;
            }
        }

        if (t_now - t_last_stats >= stats_interval_sec)
        {
            t_last_stats = t_now;
            const double elapsed = t_now - t_start;
            std::printf("[stats t=%.0fs]\n", elapsed);
            std::vector<double> spread_ok, burst_ms;
            uint64_t bursts = 0, bursts_ok = 0, actions_sent = 0, action_fail = 0;
            double eff_fps = 0, action_fps = 0;
            {
                std::lock_guard<std::mutex> lk(perf.mtx);
                spread_ok = perf.spread_us_ok;
                burst_ms = perf.action_to_buffer_ms;
                bursts = perf.bursts;
                bursts_ok = perf.bursts_ok;
                actions_sent = perf.actions_sent;
                action_fail = perf.action_fail;
                eff_fps = perf.effective_fps;
                action_fps = perf.action_fps;
            }
            std::printf("  action=%.1f fps  eff=%.1f fps  bursts=%llu ok=%.1f%% "
                        "spread_p50=%.2f us act_buf_p50=%.2f ms  host_skew=%llu\n",
                        action_fps, eff_fps,
                        static_cast<unsigned long long>(bursts),
                        bursts > 0 ? 100.0 * bursts_ok / bursts : 0.0,
                        ptp_percentile(spread_ok, 0.50),
                        ptp_percentile(burst_ms, 0.50),
                        static_cast<unsigned long long>(ptp_host_count_skew(cams, opened)));
            MaybeResyncConsumed(actx);
            for (int i = 0; i < opened; ++i)
            {
                double fps = 0;
                {
                    std::lock_guard<std::mutex> lk(cams[i].displayMtx);
                    fps = cams[i].fps;
                }
                std::printf("  cam[%d] %s  %.1f fps\n", i, cams[i].serial.c_str(), fps);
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
        const std::string status = BuildStatusLine(master_count, slave_count,
                                                 action_fps, actions_sent, action_fail);
        if (cfg.display_enable)
        {
            cv::Mat mosaic = BuildMosaic(cams, opened, status, perfLine);
            cv::imshow(WIN, mosaic);
        }

        int key = -1;
        if (cfg.display_enable)
            key = cv::waitKey(16) & 0xFF;
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(16));

        if (hooks && hooks->on_main_loop_tick)
        {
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

        if (key == 'r' || key == 'R')
        {
            std::printf("\nStarting recording -> %s\n", outDir.c_str());
            ptp_start_recording(cams, opened, outDir);
        }
        else if (key == 's' || key == 'S')
        {
            std::printf("\nStopping recording...\n");
            ptp_stop_recording(cams, opened);
        }
        else if (key == 'q' || key == 'Q' || key == 27)
        {
            std::printf("\nQuitting...\n");
            quit = true;
        }

        if (run_sec > 0 && (t_now - t_start) >= run_sec)
        {
            std::printf("\nRUN_SEC=%d reached, exiting...\n", run_sec);
            quit = true;
        }
    }

    g_ptp_exit = true;
    action_thread.join();
    PollPendingBursts(actx, frame_wait_ms, csv, hooks);
    ptp_stop_recording(cams, opened);
    for (int i = 0; i < opened; ++i)
        pthread_join(threads[i], nullptr);

    PrintPerfSummary(perf, cams, opened, NowSec() - t_start);

    for (int i = 0; i < opened; ++i)
    {
        MV_CC_StopGrabbing(cams[i].handle);
        MV_CC_CloseDevice(cams[i].handle);
        MV_CC_DestroyHandle(cams[i].handle);
    }

    if (cfg.display_enable)
        cv::destroyAllWindows();
    MV_CC_Finalize();
    std::printf("done\n");
    return 0;
}

}  // namespace hik_camera
