/**
 * @file offboard_control.cpp
 * @brief Implementation of OffboardControl for streaming PX4 position setpoints in offboard mode
 */

#include "drone_core/offboard_control.hpp"
#include "drone_core/utils/px4_topic.hpp"

#include <cmath>
#include <rmw/qos_profiles.h>

using namespace std::chrono_literals;

/**
 * @brief Constructs an OffboardControl instance
 *
 * Initializes the OffboardControlMode and TrajectorySetpoint publishers on the given PX4 namespace.
 *
 * @param node Pointer to the ROS 2 node
 * @param px4_namespace Namespace prefix for PX4 communication topics
 */
OffboardControl::OffboardControl(rclcpp::Node* node, const std::string& px4_namespace)
    : node_(node), ns_(px4_namespace)
{
    // PX4's uXRCE-DDS subscribers use BEST_EFFORT reliability and VOLATILE durability;
    // default RELIABLE publishers would fail QoS matching and drop the setpoint stream.
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 5))
        .reliability(rclcpp::ReliabilityPolicy::BestEffort)
        .durability(rclcpp::DurabilityPolicy::Volatile);

    offboard_control_mode_pub_ = node_->create_publisher<px4_msgs::msg::OffboardControlMode>(
        drone_core::px4_topic<px4_msgs::msg::OffboardControlMode>(ns_, "in/offboard_control_mode"), qos);
    trajectory_setpoint_pub_ = node_->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        drone_core::px4_topic<px4_msgs::msg::TrajectorySetpoint>(ns_, "in/trajectory_setpoint"), qos);
    RCLCPP_INFO(
        node_->get_logger(),
        "[OffboardControl] Initialized publishers: %s, %s (QoS: BEST_EFFORT).",
        offboard_control_mode_pub_->get_topic_name(),
        trajectory_setpoint_pub_->get_topic_name());
}

/**
 * @brief Destructor for OffboardControl.
 */
OffboardControl::~OffboardControl() {
    RCLCPP_INFO(node_->get_logger(), "[OffboardControl] Destructor called. Stopping timer...");
    stop();
}

/**
 * @brief Starts streaming offboard control mode and position setpoints at 10 Hz
 */
void OffboardControl::start() {
    RCLCPP_INFO(node_->get_logger(), "[OffboardControl] start() called - checking timer status...");

    if (!offboard_control_loop_timer_) {
        RCLCPP_INFO(node_->get_logger(), "[OffboardControl] Timer not exists, creating new 10Hz timer...");

        try {
            offboard_control_loop_timer_ = node_->create_wall_timer(
                100ms,
                [this]() { offboard_control_loop_timer_callback(); }
            );

            if (offboard_control_loop_timer_) {
                RCLCPP_INFO(node_->get_logger(), "[OffboardControl] Started offboard control mode publisher at 10 Hz");
            } else {
                RCLCPP_ERROR(node_->get_logger(), "[OffboardControl] Failed to create timer - returned null");
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "[OffboardControl] Exception creating timer: %s", e.what());
        }
    } else {
        RCLCPP_INFO(node_->get_logger(), "[OffboardControl] Timer already exists, not creating new one");
    }
}

/**
 * @brief Stops streaming offboard control mode and position setpoints
 *
 * Cancels and resets the 10 Hz timer.
 */
void OffboardControl::stop() {
    if (offboard_control_loop_timer_) {
        offboard_control_loop_timer_->cancel();
        offboard_control_loop_timer_.reset();
        RCLCPP_INFO(node_->get_logger(), "[OffboardControl] Stopped offboard control mode publisher");
    }
}

/**
 * @brief 10 Hz timer callback publishing OffboardControlMode and the latest position TrajectorySetpoint
 */
void OffboardControl::offboard_control_loop_timer_callback() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    ++call_count_;
    if (call_count_ % 50 == 1) {
        RCLCPP_INFO(
            node_->get_logger(),
            "[OffboardControl] Timer callback #%llu - Publishing position setpoints",
            static_cast<unsigned long long>(call_count_));
        RCLCPP_INFO(
            node_->get_logger(),
            "[OffboardControl] Current target: X=%.2f, Y=%.2f, Z=%.2f, Yaw=%.2f",
            target_x_, target_y_, target_z_, target_yaw_);
    }

    px4_msgs::msg::OffboardControlMode mode_msg{};
    mode_msg.position = true;
    mode_msg.velocity = false;
    mode_msg.acceleration = false;
    mode_msg.attitude = false;
    mode_msg.body_rate = false;
    mode_msg.timestamp = node_->get_clock()->now().nanoseconds() / 1000;
    offboard_control_mode_pub_->publish(mode_msg);

    px4_msgs::msg::TrajectorySetpoint sp_msg{};
    sp_msg.position = {target_x_, target_y_, target_z_};
    sp_msg.velocity = {NAN, NAN, NAN};
    sp_msg.yaw = target_yaw_;
    sp_msg.yawspeed = NAN;
    sp_msg.timestamp = node_->get_clock()->now().nanoseconds() / 1000;
    trajectory_setpoint_pub_->publish(sp_msg);
}

/**
 * @brief Updates the target position and yaw, and publishes one TrajectorySetpoint immediately
 *
 * Sends a desired target position (X, Y, Z in local NED frame) and yaw angle.
 * Velocity and yaw rate fields are set to NaN so PX4 controls position and yaw only.
 *
 * @param x X position in meters (NED frame)
 * @param y Y position in meters (NED frame)
 * @param z Z position in meters (NED frame, positive down)
 * @param yaw Yaw angle in radians
 */
void OffboardControl::set_target_position(float x, float y, float z, float yaw) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_x_ = x;
    target_y_ = y;
    target_z_ = z;
    target_yaw_ = yaw;

    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.position = {target_x_, target_y_, target_z_};
    msg.velocity = {NAN, NAN, NAN};
    msg.yaw = target_yaw_;
    msg.yawspeed = NAN;
    msg.timestamp = node_->get_clock()->now().nanoseconds() / 1000;
    trajectory_setpoint_pub_->publish(msg);
}
