#pragma once
// Test stand-in for PX4's land detector as drone_core sees it on PX4 v1.15.4: estimator_status_flags.cs_in_air
// (EKF2 copies !vehicle_land_detected.landed into it), re-published every 200 ms while the stub lives and the
// PX4 node is spun.

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

class LandDetectorStub {
public:
    LandDetectorStub(const rclcpp::Node::SharedPtr& px4_node, const std::string& px4_ns, bool in_air)
        : in_air_(std::make_shared<std::atomic<bool>>(in_air)) {
        pub_ = px4_node->create_publisher<px4_msgs::msg::EstimatorStatusFlags>(
            px4_ns + "out/estimator_status_flags", rclcpp::QoS(1).best_effort());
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
    static void send(rclcpp::Publisher<px4_msgs::msg::EstimatorStatusFlags>& pub, const std::atomic<bool>& in_air) {
        px4_msgs::msg::EstimatorStatusFlags f{};
        f.cs_in_air = in_air.load();
        pub.publish(f);
    }
    std::shared_ptr<std::atomic<bool>> in_air_;
    rclcpp::Publisher<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
