// Wait for PX4 (a vehicle_status message) like px4_ros2::waitForFMU, but give up as soon as the node is stopping.
// px4_ros2::waitForFMU (lib release/1.18 src/components/wait_for_fmu.cpp:14-70) polls for the publisher and then
// blocks on its own wait set for the whole timeout, and ignores shutdown. Called from a timer with no PX4 up, it held SIGTERM for up to 15 s, past Docker's 10 s stop timeout,
// so the container was SIGKILLed. Shared by drone_patrol and drone_landing (header only).
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_ros2/utils/message_version.hpp>

#include "drone_patrol/graceful_stop.hpp"

#include <algorithm>
#include <chrono>
#include <string>

namespace drone_patrol
{

// How often the wait re-checks for a stop: the longest a stop waits for it.
constexpr std::chrono::milliseconds kFmuWaitSlice{200};

// False on timeout, on a stop signal (graceful_stop.hpp) and on ROS shutdown.
inline bool wait_for_fmu_or_shutdown(
  rclcpp::Node & node, std::chrono::milliseconds timeout, const std::string & topic_namespace_prefix)
{
  // One subscription for the whole wait (re-creating it per slice would redo DDS discovery each time).
  auto sub = node.create_subscription<px4_msgs::msg::VehicleStatus>(
    topic_namespace_prefix + "fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(),
    rclcpp::QoS(1).best_effort(),
    [](px4_msgs::msg::VehicleStatus::UniquePtr) {});
  rclcpp::WaitSet wait_set;
  wait_set.add_subscription(sub);
  const auto context = node.get_node_base_interface()->get_context();
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool got = false;
  while (!got && context->is_valid() && !stop_requested()) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0) {break;}
    if (wait_set.wait(std::min(left, kFmuWaitSlice)).kind() == rclcpp::WaitResultKind::Ready) {
      px4_msgs::msg::VehicleStatus msg;
      rclcpp::MessageInfo info;
      got = sub->take(msg, info);
    }
  }
  wait_set.remove_subscription(sub);
  return got;
}

}  // namespace drone_patrol
