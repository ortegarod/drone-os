#pragma once
// Test stand-in for PX4's land detector as drone_core sees it on PX4 v1.18: vehicle_land_detected, re-published every
// 200 ms while the stub lives and the PX4 node is spun.

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>

#include "drone_core/utils/px4_topic.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

class LandDetectorStub {
public:
    LandDetectorStub(const rclcpp::Node::SharedPtr& px4_node, const std::string& px4_ns, bool in_air)
        : in_air_(std::make_shared<std::atomic<bool>>(in_air)) {
        pub_ = px4_node->create_publisher<px4_msgs::msg::VehicleLandDetected>(
            drone_core::px4_topic<px4_msgs::msg::VehicleLandDetected>(px4_ns, "out/vehicle_land_detected"),
            rclcpp::QoS(1).best_effort());
        auto pub = pub_;
        auto flag = in_air_;
        timer_ = px4_node->create_wall_timer(std::chrono::milliseconds(200), [pub, flag]() { send(*pub, *flag); });
        publish();
    }
    // Change what the land detector reports and publish it at once.
    void set_in_air(bool in_air) {
        in_air_->store(in_air);
        publish();
    }
    // Stop publishing (the input goes stale after DroneState::LANDED_STATE_STALE_NS).
    void stop() { timer_->cancel(); }
    void publish() { send(*pub_, *in_air_); }

private:
    static void send(rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>& pub, const std::atomic<bool>& in_air) {
        px4_msgs::msg::VehicleLandDetected m{};
        m.landed = !in_air.load();
        pub.publish(m);
    }
    std::shared_ptr<std::atomic<bool>> in_air_;
    rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
