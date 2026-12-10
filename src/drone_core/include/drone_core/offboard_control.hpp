/**
 * @file offboard_control.hpp
 * @brief Defines the OffboardControl class for streaming PX4 position setpoints in offboard mode
 */

#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>

/**
 * @class OffboardControl
 * @brief Streams 10 Hz offboard position control mode and trajectory setpoints to PX4
 *
 * Publishes OffboardControlMode (position=true) and position TrajectorySetpoint messages
 * at 10 Hz while active, plus an immediate TrajectorySetpoint when the target position updates.
 */
class OffboardControl {
public:
    /**
     * @brief Construct a new OffboardControl object
     * @param node Pointer to the ROS 2 node
     * @param px4_namespace PX4 namespace prefix (e.g. "/fmu/")
     */
    OffboardControl(rclcpp::Node* node, const std::string& px4_namespace);

    /**
     * @brief Destructor for OffboardControl.
     * Ensures the 10 Hz timer is stopped.
     */
    ~OffboardControl();

    /**
     * @brief Start streaming 10 Hz offboard control mode and position setpoints
     */
    void start();

    /**
     * @brief Stop streaming offboard control mode and position setpoints
     */
    void stop();

    /** @brief True while the 10 Hz setpoint publisher is running */
    bool is_active() const { return static_cast<bool>(offboard_control_loop_timer_); }

    /**
     * @brief Update the target NED position and yaw, and publish one TrajectorySetpoint immediately
     * @param x Target North position in meters (NED frame)
     * @param y Target East position in meters (NED frame)
     * @param z Target Down position in meters (NED frame, positive down)
     * @param yaw Target yaw angle in radians
     */
    void set_target_position(float x, float y, float z, float yaw);

private:
    /**
     * @brief 10 Hz timer callback publishing OffboardControlMode and the latest position TrajectorySetpoint
     */
    void offboard_control_loop_timer_callback();

    rclcpp::Node* node_;                                                                          ///< Pointer to ROS 2 node
    std::string ns_;                                                                              ///< PX4 namespace
    rclcpp::TimerBase::SharedPtr offboard_control_loop_timer_;                                    ///< 10 Hz publishing timer
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;  ///< Publisher for offboard control mode
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;     ///< Publisher for trajectory setpoints

    float target_x_{0.0f};
    float target_y_{0.0f};
    float target_z_{0.0f};
    float target_yaw_{0.0f};
    uint64_t call_count_{0};

    mutable std::mutex data_mutex_;
};
