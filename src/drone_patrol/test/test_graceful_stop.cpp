#include <gtest/gtest.h>

#include <signal.h>
#include <unistd.h>

#include <chrono>
#include <thread>

#include "drone_patrol/fmu_wait.hpp"
#include "drone_patrol/graceful_stop.hpp"

using namespace std::chrono_literals;

namespace
{
bool g_ros_up_in_destructor = false;

// Like patrol_node / landing_node with no PX4: the registration timer sits in the 15 s FMU wait when the stop comes.
class WaitingNode : public rclcpp::Node
{
public:
  WaitingNode()
  : Node("graceful_stop_test")
  {
    _timer = create_wall_timer(
      10ms, [this]() {
        _timer->cancel();
        drone_patrol::wait_for_fmu_or_shutdown(*this, 15s, "/graceful_stop_test_no_px4/");
      });
  }
  ~WaitingNode() override {g_ros_up_in_destructor = rclcpp::ok();}   // px4_ros2 publishes its unregister here

private:
  rclcpp::TimerBase::SharedPtr _timer;
};
}  // namespace

// SIGTERM (docker stop) mid FMU wait: spin returns within a wait slice, exit code 0, and the node is destroyed while
// ROS is still up so PX4 gets the unregister.
TEST(GracefulStopTest, SigtermEndsSpinQuicklyAndDestroysTheNodeBeforeShutdown) {
  drone_patrol::block_stop_signals();
  rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::thread killer([]() {std::this_thread::sleep_for(500ms); kill(getpid(), SIGTERM);});
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(drone_patrol::spin_until_stop_signal(std::make_shared<WaitingNode>()), 0);
  const auto took = std::chrono::steady_clock::now() - t0;
  killer.join();
  EXPECT_GE(took, 450ms);
  EXPECT_LT(took, 500ms + 2 * drone_patrol::kFmuWaitSlice + 300ms);
  EXPECT_TRUE(drone_patrol::stop_requested());
  EXPECT_TRUE(g_ros_up_in_destructor);
  EXPECT_FALSE(rclcpp::ok());
}
