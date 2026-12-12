// Stop a PX4 external-mode node on SIGINT / SIGTERM so PX4 hears it go: the node is destroyed while ROS is still up.
// With rclcpp's own signal handler the context is shut down first, so px4_ros2's ~Registration (which publishes
// fmu/in/unregister_ext_component) runs on a dead context and the publish is silently dropped: PX4 only notices the
// mode is gone when its replies time out. Used by patrol_node and landing_node (header only):
//
//   drone_patrol::block_stop_signals();   // first thing in main, before any thread exists
//   rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
//   return drone_patrol::spin_until_stop_signal(std::make_shared<Node>());
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <signal.h>

#include <atomic>
#include <memory>
#include <thread>

namespace drone_patrol
{

inline std::atomic<bool> & stop_flag()
{
  static std::atomic<bool> flag{false};
  return flag;
}

// True once SIGINT / SIGTERM arrived: long waits inside callbacks (fmu_wait.hpp) give up on it.
inline bool stop_requested() {return stop_flag().load();}

inline sigset_t stop_signals()
{
  sigset_t set;
  sigemptyset(&set);
  sigaddset(&set, SIGINT);
  sigaddset(&set, SIGTERM);
  return set;
}

// Block SIGINT / SIGTERM in this thread and every thread created after it (DDS, executor), so only the waiter in
// spin_until_stop_signal takes them.
inline void block_stop_signals()
{
  const sigset_t set = stop_signals();
  pthread_sigmask(SIG_BLOCK, &set, nullptr);
}

// Spin until SIGINT / SIGTERM, then destroy the node and only then shut ROS down. Returns the exit code (0).
inline int spin_until_stop_signal(std::shared_ptr<rclcpp::Node> node)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::atomic<bool> spinning{true};
  std::thread waiter([&]() {
      const sigset_t set = stop_signals();
      const timespec slice{0, 200 * 1000 * 1000};
      while (spinning) {
        const int sig = sigtimedwait(&set, nullptr, &slice);
        if (sig == SIGINT || sig == SIGTERM) {
          RCLCPP_INFO(node->get_logger(), "signal %d: stopping", sig);
          stop_flag() = true;
          executor.cancel();
          return;
        }
      }
    });
  executor.spin();
  spinning = false;
  waiter.join();
  executor.remove_node(node);
  node.reset();   // destructors still have a live context: PX4 gets the unregister
  rclcpp::shutdown();
  return 0;
}

}  // namespace drone_patrol
