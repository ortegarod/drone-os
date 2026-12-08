#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <chrono>
#include <memory>

#include "drone_core/drone_state.hpp"
#include "drone_core/utils/state_enums.hpp"
#include <drone_interfaces/msg/drone_state.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

using namespace std::chrono_literals;

namespace {

template <typename Pred>
bool spin_until(const rclcpp::Node::SharedPtr& node, Pred pred, std::chrono::milliseconds timeout = 1500ms) {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
        exec.spin_some();
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    return pred();
}

}  // namespace

TEST(DroneStateEnumsTest, SensorGpsFixTypeMappingMatchesPx4Msg) {
    using px4_msgs::msg::SensorGps;
    EXPECT_EQ(sensor_gps_fix_type_to_string(0), "NONE");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_NONE), "NONE");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_2D), "2D");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_3D), "3D");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_RTCM_CODE_DIFFERENTIAL), "DGPS");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_RTK_FLOAT), "RTK_FLOAT");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_RTK_FIXED), "RTK_FIXED");
    EXPECT_EQ(sensor_gps_fix_type_to_string(SensorGps::FIX_TYPE_EXTRAPOLATED), "EXTRAPOLATED");
    EXPECT_EQ(sensor_gps_fix_type_to_string(99), "UNKNOWN");
}

TEST(DroneStateBridgeTest, BridgesSensorGpsHealthAndAutoDescendMode) {
    auto node = std::make_shared<rclcpp::Node>("test_drone_state_node");
    DroneState state(node.get(), "/test_px4/fmu/", "test_drone");

    auto gps_pub = node->create_publisher<px4_msgs::msg::SensorGps>(
        "/test_px4/fmu/out/vehicle_gps_position", rclcpp::QoS(1).best_effort());
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_px4/fmu/out/vehicle_local_position", rclcpp::QoS(1).best_effort());

    drone_interfaces::msg::DroneState latest;
    bool got_state = false;
    auto state_sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_drone/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr msg) {
            latest = *msg;
            got_state = true;
        });

    // Before any SensorGps sample arrives, gps_fix_type must be "UNKNOWN" (not empty).
    ASSERT_TRUE(spin_until(node, [&]() { return got_state; }));
    EXPECT_EQ(latest.gps_fix_type, "UNKNOWN");

    // Publish healthy 3D fix with warning-level jamming & spoofing.
    px4_msgs::msg::SensorGps gps{};
    gps.fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_3D;
    gps.satellites_used = 12;
    gps.eph = 0.85f;
    gps.epv = 1.65f;
    gps.hdop = 0.68f;
    gps.vdop = 1.05f;
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_WARNING;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_INDICATED;
    gps_pub->publish(gps);

    ASSERT_TRUE(spin_until(node, [&]() { return latest.gps_fix_type == "3D"; }));
    EXPECT_EQ(latest.gps_satellites_used, 12u);
    EXPECT_NEAR(latest.gps_accuracy_horizontal, 0.85f, 1e-4f);
    EXPECT_NEAR(latest.gps_accuracy_vertical, 1.65f, 1e-4f);
    EXPECT_NEAR(latest.gps_hdop, 0.68f, 1e-4f);
    EXPECT_NEAR(latest.gps_vdop, 1.05f, 1e-4f);
    EXPECT_TRUE(latest.gps_jamming_detected);
    EXPECT_TRUE(latest.gps_spoofing_detected);

    // Simulate GPS loss + PX4 v1.15.4 NAVIGATION_STATE_DESCEND (12) with barometer z_valid=true, xy_valid=false.
    gps.fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_NONE;
    gps.satellites_used = 0;
    gps.eph = NAN;
    gps.epv = INFINITY;
    gps.hdop = 100.0f;
    gps.vdop = 100.0f;
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_OK;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_NONE;
    gps_pub->publish(gps);

    px4_msgs::msg::VehicleLocalPosition lpos{};
    lpos.xy_valid = false;
    lpos.z_valid = true;
    lpos.v_xy_valid = false;
    lpos.v_z_valid = true;
    lpos.heading_good_for_control = true;
    lpos.z = -24.5f;
    lpos.vz = 0.7f;
    lpos.heading = static_cast<float>(M_PI / 2.0);  // 90 deg East
    lpos_pub->publish(lpos);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_DESCEND;
    vs.nav_state_user_intention = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.failsafe = true;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_until(node, [&]() {
        return latest.gps_fix_type == "NONE" && latest.nav_state == "AUTO_DESCEND";
    }));
    EXPECT_EQ(latest.gps_satellites_used, 0u);
    EXPECT_FLOAT_EQ(latest.gps_accuracy_horizontal, 0.0f);  // sanitized from NaN
    EXPECT_FLOAT_EQ(latest.gps_accuracy_vertical, 0.0f);    // sanitized from Inf
    EXPECT_FALSE(latest.gps_jamming_detected);
    EXPECT_FALSE(latest.gps_spoofing_detected);
    EXPECT_EQ(latest.nav_state_user_intention, "AUTO_LOITER");
    EXPECT_TRUE(latest.failsafe);
    EXPECT_FALSE(latest.position_valid);
    EXPECT_NEAR(latest.local_z, -24.5f, 1e-3f);
    EXPECT_NEAR(latest.velocity_z, 0.7f, 1e-3f);
    EXPECT_TRUE(latest.compass_heading_valid);
    EXPECT_TRUE(std::isfinite(latest.compass_heading));
    EXPECT_NEAR(latest.compass_heading, 90.0f, 0.5f);
}

TEST(DroneStateBridgeTest, CompassHeadingInvalidWhenNotGoodOrStale) {
    auto node = std::make_shared<rclcpp::Node>("test_compass_validity_node");
    DroneState state(node.get(), "/test_cmp_px4/fmu/", "test_cmp_drone");

    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_cmp_px4/fmu/out/vehicle_local_position", rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest_msg;
    bool got_msg = false;
    auto state_sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_cmp_drone/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr msg) {
            latest_msg = *msg;
            got_msg = true;
        });

    // Initially no heading sample -> NaN and compass_heading_valid=false
    EXPECT_TRUE(std::isnan(state.get_latest_compass_heading()));
    ASSERT_TRUE(spin_until(node, [&]() { return got_msg; }));
    EXPECT_FALSE(latest_msg.compass_heading_valid);

    // Finite heading with heading_good_for_control=false must report NaN and compass_heading_valid=false
    px4_msgs::msg::VehicleLocalPosition lpos{};
    lpos.heading = static_cast<float>(M_PI / 2.0);  // 90 deg
    lpos.heading_good_for_control = false;
    lpos_pub->publish(lpos);
    ASSERT_TRUE(spin_until(node, [&]() { return !state.is_local_position_stale(); }));
    EXPECT_TRUE(std::isnan(state.get_latest_compass_heading()));
    got_msg = false;
    ASSERT_TRUE(spin_until(node, [&]() { return got_msg; }));
    EXPECT_FALSE(latest_msg.compass_heading_valid);

    // Valid heading -> finite ~90 deg and compass_heading_valid=true
    lpos.heading_good_for_control = true;
    lpos_pub->publish(lpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return std::isfinite(state.get_latest_compass_heading()) && latest_msg.compass_heading_valid;
    }));
    EXPECT_NEAR(state.get_latest_compass_heading(), 90.0f, 0.5f);
    EXPECT_NEAR(latest_msg.compass_heading, 90.0f, 0.5f);

    // After > 1 s without a new VehicleLocalPosition -> stale -> NaN and compass_heading_valid=false
    std::this_thread::sleep_for(1100ms);
    EXPECT_TRUE(std::isnan(state.get_latest_compass_heading()));
    ASSERT_TRUE(spin_until(node, [&]() { return !latest_msg.compass_heading_valid; }));
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
