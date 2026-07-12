#include "hik_camera/ros_bridge.hpp"

#include "hik_camera/ptp_action_preview.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // RosBridge uses shared_from_this(); node/bridge must be created after
  // make_shared — never call shared_from_this() inside a Node constructor.
  auto node = std::make_shared<rclcpp::Node>("hik_camera_node");
  auto bridge = std::make_shared<hik_camera::RosBridge>(node);

  std::thread spin_thread([node]() {
      rclcpp::spin(node);
    });

  const hik_camera::PtpConfig cfg = bridge->load_config_from_params();
  hik_camera::RosHooks & hooks = bridge->make_hooks();

  RCLCPP_INFO(
    node->get_logger(),
    "Config: %dx%d @ %.1f Hz, exposure=%.0f us, gain=%.1f dB, packet=%d, ptp=%s, display=%s",
    cfg.width, cfg.height, cfg.frame_rate, cfg.exposure_us, cfg.gain_db, cfg.packet_size,
    cfg.ptp_enable ? "on" : "off", cfg.display_enable ? "on" : "off");
  RCLCPP_INFO(
    node->get_logger(),
    "Action keys: device=%u group=%u mask=%u, frame_wait_ms=%d, ptp_wait_sec=%d",
    cfg.action_device_key, cfg.action_group_key, cfg.action_group_mask,
    cfg.frame_wait_ms, cfg.ptp_wait_sec);
  RCLCPP_INFO(node->get_logger(), "Starting PTP + Action Command acquisition");

  const int rc = hik_camera::run_ptp_action_preview(cfg, &hooks);

  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return rc;
}
