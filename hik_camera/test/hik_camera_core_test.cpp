#include <gtest/gtest.h>

#include <vector>
#include <limits>

#include "hik_camera/ptp_action_preview.hpp"

namespace hik_camera
{

static PendingCapturedFrame MakeFrame(uint64_t trigger_index, uint64_t sequence)
{
  PendingCapturedFrame frame;
  frame.raw_frame = cv::Mat(2, 2, CV_8UC1, cv::Scalar(sequence));
  frame.metadata.trigger_index = trigger_index;
  frame.metadata.capture_sequence = sequence;
  return frame;
}

TEST(PtpConfigTest, DefaultsAreSafeAndConsistent)
{
  const PtpConfig config;

  EXPECT_EQ(config.width, PTP_DISPLAY_W);
  EXPECT_EQ(config.height, PTP_DISPLAY_H);
  EXPECT_FLOAT_EQ(config.frame_rate, 30.0F);
  EXPECT_EQ(config.max_cameras, PTP_MAX_CAM);
  EXPECT_FALSE(config.record_enable);
  EXPECT_TRUE(config.camera_serials.empty());
}

TEST(PercentileTest, EmptySamplesReturnZero)
{
  EXPECT_DOUBLE_EQ(ptp_percentile({}, 0.5), 0.0);
}

TEST(PercentileTest, SortsAndInterpolatesSamples)
{
  const std::vector<double> samples{40.0, 10.0, 30.0, 20.0};

  EXPECT_DOUBLE_EQ(ptp_percentile(samples, 0.0), 10.0);
  EXPECT_DOUBLE_EQ(ptp_percentile(samples, 0.5), 25.0);
  EXPECT_DOUBLE_EQ(ptp_percentile(samples, 1.0), 40.0);
}

TEST(ConfigValidationTest, AcceptsSingleCameraProfile)
{
  PtpConfig config;
  config.single_camera_mode = true;
  config.max_cameras = 1;
  config.camera_serials = {"DA0000000"};
  config.stable_identity_enable = true;
  config.camera_names = {"test_camera"};
  config.camera_frame_ids = {"test_camera_optical_frame"};
  config.camera_calibration_urls = {""};
  config.width = 1080;
  config.height = 720;
  config.frame_rate = 30.0F;
  config.exposure_us = 10000.0F;
  config.gain_db = 5.0F;
  config.packet_size = 9000;

  EXPECT_TRUE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RejectsUnsafeAcquisitionValues)
{
  PtpConfig config;
  config.width = 0;
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.width = 1080;
  config.exposure_us = 40000.0F;
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.exposure_us = 10000.0F;
  config.packet_size = 10000;
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RequiresExactlyOneSerialInSingleCameraMode)
{
  PtpConfig config;
  config.single_camera_mode = true;
  config.max_cameras = 1;

  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.camera_serials = {"DA0000000", "DA0000001"};
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RejectsDuplicateStableIdentities)
{
  PtpConfig config;
  config.stable_identity_enable = true;
  config.camera_names = {"left", "left"};
  config.camera_serials = {"DA0000000", "DA0000001"};
  config.camera_frame_ids = {"left_optical_frame", "right_optical_frame"};
  config.camera_calibration_urls = {"", ""};

  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, StrictPtpRequiresSafeStopAndTwoSerials)
{
  PtpConfig config;
  config.ptp_strict_mode = true;
  config.camera_serials = {"DA0000000"};
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.camera_serials.push_back("DA0000001");
  config.ptp_loss_policy = "stop";
  EXPECT_TRUE(ptp_validate_config(config).empty());

  config.ptp_enable = false;
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RejectsUnknownPtpFallbackPolicies)
{
  PtpConfig config;
  config.ptp_loss_policy = "restart";
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.ptp_loss_policy = "continue";
  config.scheduled_action_fallback = "guess";
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RejectsNegativeTransportDelays)
{
  PtpConfig config;
  config.inter_packet_delay_us = -1;
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.inter_packet_delay_us = 0;
  config.frame_transmission_delay_step_us = -1;
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, RejectsNonPositiveActionClockRefresh)
{
  PtpConfig config;
  config.action_clock_refresh_sec = 0;
  EXPECT_FALSE(ptp_validate_config(config).empty());
}

TEST(ConfigValidationTest, ScheduledLeadMustFitInsideFramePeriod)
{
  PtpConfig config;
  config.action_time_enable = 1;
  config.frame_rate = 60.0F;
  config.action_lead_ms = 20;
  EXPECT_FALSE(ptp_validate_config(config).empty());

  config.action_lead_ms = 5;
  EXPECT_TRUE(ptp_validate_config(config).empty());
}

TEST(CameraMatchingTest, ConfigurationOrderOverridesDiscoveryOrder)
{
  std::vector<int> indices;
  const std::string error = ptp_match_camera_serials(
    {"right_serial", "left_serial"},
    {"left_serial", "right_serial"}, 2, indices);

  EXPECT_TRUE(error.empty());
  EXPECT_EQ(indices, (std::vector<int>{1, 0}));
}

TEST(CameraMatchingTest, RejectsMissingSerial)
{
  std::vector<int> indices;
  const std::string error = ptp_match_camera_serials(
    {"missing_serial"}, {"present_serial"}, 1, indices);

  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(indices.empty());
}

TEST(FrameMetadataTest, CombinesTimestampAcrossLowWordRollover)
{
  EXPECT_EQ(ptp_combine_device_timestamp(1, 0), UINT64_C(1) << 32);
  EXPECT_EQ(
    ptp_combine_device_timestamp(1, std::numeric_limits<uint32_t>::max()),
    (UINT64_C(2) << 32) - 1);
}

TEST(FrameMetadataTest, RejectsDuplicateAndStaleSnapshots)
{
  EXPECT_FALSE(ptp_is_new_capture_sequence(10, 0));
  EXPECT_FALSE(ptp_is_new_capture_sequence(10, 10));
  EXPECT_FALSE(ptp_is_new_capture_sequence(10, 9));
  EXPECT_TRUE(ptp_is_new_capture_sequence(10, 11));
}

TEST(BurstFrameQueueTest, PublishesOnlyCompleteBurstsInTriggerOrder)
{
  BurstFrameQueue queue(2, 4);
  EXPECT_TRUE(queue.push(0, MakeFrame(10, 1)));
  EXPECT_TRUE(queue.push(0, MakeFrame(11, 2)));
  EXPECT_TRUE(queue.push(1, MakeFrame(11, 2)));

  CapturedBurst burst;
  EXPECT_FALSE(queue.try_pop(burst));
  EXPECT_TRUE(queue.push(1, MakeFrame(10, 1)));
  ASSERT_TRUE(queue.try_pop(burst));
  EXPECT_EQ(burst.trigger_index, 10U);
  ASSERT_TRUE(queue.try_pop(burst));
  EXPECT_EQ(burst.trigger_index, 11U);
}

TEST(BurstFrameQueueTest, DropsWholeOldestBurstAndRejectsLateFrames)
{
  BurstFrameQueue queue(2, 2);
  EXPECT_TRUE(queue.push(0, MakeFrame(20, 1)));
  EXPECT_TRUE(queue.push(0, MakeFrame(21, 2)));
  EXPECT_TRUE(queue.push(0, MakeFrame(22, 3)));
  EXPECT_FALSE(queue.push(1, MakeFrame(20, 1)));

  const BurstQueueStatistics stats = queue.statistics();
  EXPECT_EQ(stats.dropped_incomplete, 1U);
  EXPECT_EQ(stats.late_frames, 1U);
  EXPECT_EQ(stats.depth, 2U);
}

TEST(BurstFrameQueueTest, RejectsDuplicateCameraFrames)
{
  BurstFrameQueue queue(2);
  EXPECT_TRUE(queue.push(0, MakeFrame(30, 1)));
  EXPECT_FALSE(queue.push(0, MakeFrame(30, 2)));
  EXPECT_EQ(queue.statistics().duplicate_frames, 1U);
}

TEST(BurstFrameQueueTest, ResetRemovesWarmupFramesAndCounters)
{
  BurstFrameQueue queue(2, 1);
  EXPECT_TRUE(queue.push(0, MakeFrame(40, 1)));
  EXPECT_TRUE(queue.push(0, MakeFrame(41, 2)));
  queue.reset();
  const BurstQueueStatistics stats = queue.statistics();
  EXPECT_EQ(stats.depth, 0U);
  EXPECT_EQ(stats.dropped_incomplete, 0U);
  EXPECT_TRUE(queue.push(0, MakeFrame(40, 3)));
}

TEST(FrameMetadataTest, ConvertsMonotonicTimestampWithCapturedOffset)
{
  EXPECT_EQ(ptp_monotonic_to_ros_time_ns(100, 25), 125);
  EXPECT_EQ(ptp_monotonic_to_ros_time_ns(100, -125), 0);
  EXPECT_EQ(
    ptp_monotonic_to_ros_time_ns(std::numeric_limits<uint64_t>::max(), 1),
    std::numeric_limits<int64_t>::max());
}

TEST(ScheduledActionTest, ProjectsHostTargetIntoPtpClockWithoutIo)
{
  EXPECT_EQ(
    ptp_project_action_time_ns(1000000, 500000, 533333, 20000),
    1053333U);
}

TEST(ScheduledActionTest, RejectsHostTargetsBeforeCalibrationReference)
{
  EXPECT_EQ(ptp_project_action_time_ns(1000, 500, 499, 20), 0U);
}

}  // namespace hik_camera
