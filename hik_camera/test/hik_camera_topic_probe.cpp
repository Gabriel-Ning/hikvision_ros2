#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hik_camera_topic_probe");

  const std::string topic = node->declare_parameter<std::string>(
    "topic", "/cameras/task3_camera/image_raw");
  const double duration_sec = node->declare_parameter<double>("duration_sec", 10.0);

  uint64_t received = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  std::string encoding;
  auto first = std::chrono::steady_clock::time_point{};
  auto last = std::chrono::steady_clock::time_point{};

  auto subscription = node->create_subscription<sensor_msgs::msg::Image>(
    topic, rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
      const auto now = std::chrono::steady_clock::now();
      if (received == 0) {
        first = now;
      }
      last = now;
      ++received;
      width = msg->width;
      height = msg->height;
      encoding = msg->encoding;
    });

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(duration_sec);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(1ms);
  }

  double measured_sec = 0.0;
  if (received > 1) {
    measured_sec = std::chrono::duration<double>(last - first).count();
  }
  const double rate = measured_sec > 0.0 ?
    static_cast<double>(received - 1) / measured_sec : 0.0;
  std::printf(
    "topic=%s received=%llu interval=%.3f rate=%.3fHz size=%ux%u encoding=%s\n",
    topic.c_str(), static_cast<unsigned long long>(received), measured_sec, rate,
    width, height, encoding.c_str());

  rclcpp::shutdown();
  return received > 1 ? 0 : 1;
}
