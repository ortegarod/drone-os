#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "drone_core/offboard_control.hpp"
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>

using namespace std::chrono_literals;

namespace {

struct OffboardHarness {
    std::string px4_ns;
    rclcpp::Node::SharedPtr ctrl_node;
    rclcpp::Node::SharedPtr probe_node;
    std::unique_ptr<OffboardControl> offboard;

    explicit OffboardHarness(const std::string& tag) {
        static std::atomic<int> seq{0};
        const int id = ++seq;
        px4_ns = "/test_offboard_" + tag + "_" + std::to_string(id) + "/fmu/";
        ctrl_node = std::make_shared<rclcpp::Node>("test_offboard_ctrl_" + tag + "_" + std::to_string(id));
        probe_node = std::make_shared<rclcpp::Node>("test_offboard_probe_" + tag + "_" + std::to_string(id));
        offboard = std::make_unique<OffboardControl>(ctrl_node.get(), px4_ns);
    }
};

void spin_for(rclcpp::executors::SingleThreadedExecutor& exec, std::chrono::milliseconds duration) {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < duration) {
        exec.spin_some();
        std::this_thread::sleep_for(5ms);
    }
    exec.spin_some();
}

}  // namespace

TEST(OffboardControlTest, DoesNotCreateGotoSetpointPublisher) {
    OffboardHarness h("pubs");

    const std::string mode_topic = h.px4_ns + "in/offboard_control_mode";
    const std::string traj_topic = h.px4_ns + "in/trajectory_setpoint";
    const std::string goto_topic = h.px4_ns + "in/goto_setpoint";

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(h.ctrl_node);
    exec.add_node(h.probe_node);

    using Counts = std::array<size_t, 3>;
    Counts last_counts{0, 0, 0};
    auto stable_since = std::chrono::steady_clock::now();
    const auto start = stable_since;
    constexpr auto kMaxWait = 1800ms;
    constexpr auto kStableWindow = 250ms;

    while (std::chrono::steady_clock::now() - start < kMaxWait) {
        exec.spin_some();
        const Counts ctrl_counts{
            h.ctrl_node->count_publishers(mode_topic),
            h.ctrl_node->count_publishers(traj_topic),
            h.ctrl_node->count_publishers(goto_topic),
        };
        const Counts probe_counts{
            h.probe_node->count_publishers(mode_topic),
            h.probe_node->count_publishers(traj_topic),
            h.probe_node->count_publishers(goto_topic),
        };
        const auto now = std::chrono::steady_clock::now();
        const bool expected_ready = ctrl_counts[0] >= 1 && ctrl_counts[1] >= 1;
        if (!expected_ready || ctrl_counts != probe_counts || ctrl_counts != last_counts) {
            last_counts = ctrl_counts;
            stable_since = now;
        } else if (now - stable_since >= kStableWindow) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }

    EXPECT_EQ(h.ctrl_node->count_publishers(mode_topic), 1u) << "topic: " << mode_topic;
    EXPECT_EQ(h.ctrl_node->count_publishers(traj_topic), 1u) << "topic: " << traj_topic;
    EXPECT_EQ(h.ctrl_node->count_publishers(goto_topic), 0u) << "topic: " << goto_topic;
    EXPECT_EQ(h.probe_node->count_publishers(goto_topic), 0u) << "topic: " << goto_topic;
}

TEST(OffboardControlTest, StreamsPositionSetpointsAndStopsCleanly) {
    OffboardHarness h("stream");

    const std::string mode_topic = h.px4_ns + "in/offboard_control_mode";
    const std::string traj_topic = h.px4_ns + "in/trajectory_setpoint";

    auto sub_qos = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 20))
        .reliability(rclcpp::ReliabilityPolicy::BestEffort)
        .durability(rclcpp::DurabilityPolicy::Volatile);

    std::vector<px4_msgs::msg::OffboardControlMode> mode_msgs;
    std::vector<px4_msgs::msg::TrajectorySetpoint> traj_msgs;

    auto mode_sub = h.probe_node->create_subscription<px4_msgs::msg::OffboardControlMode>(
        mode_topic, sub_qos,
        [&](const px4_msgs::msg::OffboardControlMode::SharedPtr msg) {
            mode_msgs.push_back(*msg);
        });
    auto traj_sub = h.probe_node->create_subscription<px4_msgs::msg::TrajectorySetpoint>(
        traj_topic, sub_qos,
        [&](const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg) {
            traj_msgs.push_back(*msg);
        });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(h.ctrl_node);
    exec.add_node(h.probe_node);

    const auto match_start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - match_start < 1800ms) {
        exec.spin_some();
        if (h.ctrl_node->count_subscribers(mode_topic) == 1u &&
            h.ctrl_node->count_subscribers(traj_topic) == 1u &&
            h.probe_node->count_publishers(mode_topic) == 1u &&
            h.probe_node->count_publishers(traj_topic) == 1u) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_EQ(h.ctrl_node->count_subscribers(mode_topic), 1u);
    ASSERT_EQ(h.ctrl_node->count_subscribers(traj_topic), 1u);

    EXPECT_FALSE(h.offboard->is_active());
    h.offboard->start();
    EXPECT_TRUE(h.offboard->is_active());
    h.offboard->set_target_position(1.0f, 2.0f, -3.0f, 0.5f);

    spin_for(exec, 400ms);

    ASSERT_GE(mode_msgs.size(), 3u);
    for (const auto& m : mode_msgs) {
        EXPECT_TRUE(m.position);
        EXPECT_FALSE(m.velocity);
        EXPECT_FALSE(m.acceleration);
        EXPECT_FALSE(m.attitude);
        EXPECT_FALSE(m.body_rate);
        EXPECT_FALSE(m.thrust_and_torque);
        EXPECT_FALSE(m.direct_actuator);
        EXPECT_GT(m.timestamp, 0u);
    }

    // At least 1 immediate TrajectorySetpoint from set_target_position + >= 3 from the 10 Hz loop.
    ASSERT_GE(traj_msgs.size(), 4u);
    for (const auto& sp : traj_msgs) {
        EXPECT_FLOAT_EQ(sp.position[0], 1.0f);
        EXPECT_FLOAT_EQ(sp.position[1], 2.0f);
        EXPECT_FLOAT_EQ(sp.position[2], -3.0f);
        EXPECT_TRUE(std::isnan(sp.velocity[0]));
        EXPECT_TRUE(std::isnan(sp.velocity[1]));
        EXPECT_TRUE(std::isnan(sp.velocity[2]));
        EXPECT_FLOAT_EQ(sp.yaw, 0.5f);
        EXPECT_TRUE(std::isnan(sp.yawspeed));
        EXPECT_GT(sp.timestamp, 0u);
    }

    h.offboard->stop();
    EXPECT_FALSE(h.offboard->is_active());

    // Drain any DDS packet published right before stop() was called, then verify silence over 300 ms.
    spin_for(exec, 20ms);
    const size_t mode_count_after_stop = mode_msgs.size();
    spin_for(exec, 300ms);
    EXPECT_EQ(mode_msgs.size(), mode_count_after_stop);

    // set_target_position still publishes one TrajectorySetpoint immediately even when stopped.
    const size_t traj_count_before_immediate = traj_msgs.size();
    h.offboard->set_target_position(-4.0f, 5.0f, -6.0f, -0.25f);
    const auto imm_start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - imm_start < 300ms &&
           traj_msgs.size() == traj_count_before_immediate) {
        exec.spin_some();
        std::this_thread::sleep_for(5ms);
    }
    ASSERT_EQ(traj_msgs.size(), traj_count_before_immediate + 1u);
    const auto& imm = traj_msgs.back();
    EXPECT_FLOAT_EQ(imm.position[0], -4.0f);
    EXPECT_FLOAT_EQ(imm.position[1], 5.0f);
    EXPECT_FLOAT_EQ(imm.position[2], -6.0f);
    EXPECT_TRUE(std::isnan(imm.velocity[0]));
    EXPECT_TRUE(std::isnan(imm.velocity[1]));
    EXPECT_TRUE(std::isnan(imm.velocity[2]));
    EXPECT_FLOAT_EQ(imm.yaw, -0.25f);
    EXPECT_TRUE(std::isnan(imm.yawspeed));
    EXPECT_EQ(mode_msgs.size(), mode_count_after_stop);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
