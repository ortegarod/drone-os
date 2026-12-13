#include <px4_ros2/utils/message_version.hpp>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "drone_patrol/fmu_wait.hpp"

using namespace std::chrono_literals;

// One ROS context for the process (rclcpp can't init again after a shutdown); the shutdown test runs last.
class FmuWaitTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}}
};

TEST_F(FmuWaitTest, ReturnsOnVehicleStatusAndTimesOutWithout) {
  auto node = std::make_shared<rclcpp::Node>("fmu_wait_px4_test");
  auto t0 = std::chrono::steady_clock::now();
  EXPECT_FALSE(drone_patrol::wait_for_fmu_or_shutdown(*node, 500ms, "/fmu_wait_test_quiet/"));
  EXPECT_GE(std::chrono::steady_clock::now() - t0, 500ms);

  auto px4 = std::make_shared<rclcpp::Node>("fake_px4");
  auto pub = px4->create_publisher<px4_msgs::msg::VehicleStatus>(
    "/fmu_wait_test_px4/fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
  std::atomic<bool> stop{false};
  std::thread publisher([&]() {
      while (!stop) {pub->publish(px4_msgs::msg::VehicleStatus{}); std::this_thread::sleep_for(50ms);}
    });
  t0 = std::chrono::steady_clock::now();
  EXPECT_TRUE(drone_patrol::wait_for_fmu_or_shutdown(*node, 10s, "/fmu_wait_test_px4/"));
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 5s);
  stop = true;
  publisher.join();
}

// patrol_node / landing_node wait for PX4 inside a timer; a stop must not wait out the 15 s (Docker kills at 10 s).
// The stop signal path (stop_requested) is covered by test_graceful_stop.
TEST_F(FmuWaitTest, ShutdownEndsTheWaitWithinASlice) {
  auto node = std::make_shared<rclcpp::Node>("fmu_wait_shutdown_test");
  std::thread stopper([]() {std::this_thread::sleep_for(300ms); rclcpp::shutdown();});
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_FALSE(drone_patrol::wait_for_fmu_or_shutdown(*node, 15s, "/fmu_wait_test_no_px4/"));
  const auto took = std::chrono::steady_clock::now() - t0;
  stopper.join();
  EXPECT_GE(took, 250ms);
  EXPECT_LT(took, 300ms + drone_patrol::kFmuWaitSlice + 300ms);
}
