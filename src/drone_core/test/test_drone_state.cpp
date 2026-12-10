#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <chrono>
#include <memory>
#include <thread>

#include "drone_core/drone_state.hpp"
#include "drone_core/utils/state_enums.hpp"
#include <drone_interfaces/msg/drone_state.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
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

TEST(DroneStatePositionPathTest, GlobalPositionValidityGateAndStorage) {
    auto node = std::make_shared<rclcpp::Node>("test_gpos_path_node");
    DroneState state(node.get(), "/test_gpos_px4/fmu/", "test_gpos_drone");

    auto gpos_pub = node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/test_gpos_px4/fmu/out/vehicle_global_position", rclcpp::QoS(1).best_effort());
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_gpos_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_arming_state() == ArmingState::DISARMED; }));

    double lat = 0.0, lon = 0.0;
    float alt = 0.0f;
    double home_lat = 0.0, home_lon = 0.0;
    float home_alt = 0.0f;

    // 1. eph above threshold (5.0 m): values are stored, but global position is invalid and home is not set.
    px4_msgs::msg::VehicleGlobalPosition gpos{};
    gpos.lat = 47.397742;
    gpos.lon = 8.545594;
    gpos.alt = 488.5f;
    gpos.eph = 6.5f;
    gpos.epv = 2.0f;
    gpos.dead_reckoning = false;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return state.get_position_fix_state() == PositionFixState::ALT_VALID;
    }));
    EXPECT_FALSE(state.get_latest_global_position(lat, lon, alt));
    EXPECT_DOUBLE_EQ(lat, 47.397742);
    EXPECT_DOUBLE_EQ(lon, 8.545594);
    EXPECT_FLOAT_EQ(alt, 488.5f);
    EXPECT_FALSE(state.get_home(home_lat, home_lon, home_alt));

    // 2. dead_reckoning = true even with low eph/epv: values are stored, validity is false.
    gpos.lat = 47.400123;
    gpos.lon = 8.550456;
    gpos.alt = 500.25f;
    gpos.eph = 1.2f;
    gpos.epv = 2.0f;
    gpos.dead_reckoning = true;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return state.get_position_fix_state() == PositionFixState::NO_FIX;
    }));
    EXPECT_FALSE(state.get_latest_global_position(lat, lon, alt));
    EXPECT_DOUBLE_EQ(lat, 47.400123);
    EXPECT_DOUBLE_EQ(lon, 8.550456);
    EXPECT_FLOAT_EQ(alt, 500.25f);
    EXPECT_FALSE(state.get_home(home_lat, home_lon, home_alt));

    // 3. Good message (eph < 5.0, epv < 10.0, !dead_reckoning): valid with published values; updates home while disarmed.
    gpos.lat = 47.401234;
    gpos.lon = 8.551234;
    gpos.alt = 512.75f;
    gpos.eph = 1.2f;
    gpos.epv = 2.0f;
    gpos.dead_reckoning = false;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return state.get_latest_global_position(lat, lon, alt);
    }));
    EXPECT_EQ(state.get_position_fix_state(), PositionFixState::BOTH_VALID);
    EXPECT_DOUBLE_EQ(lat, 47.401234);
    EXPECT_DOUBLE_EQ(lon, 8.551234);
    EXPECT_FLOAT_EQ(alt, 512.75f);
    EXPECT_TRUE(state.get_home(home_lat, home_lon, home_alt));
    EXPECT_DOUBLE_EQ(home_lat, 47.401234);
    EXPECT_DOUBLE_EQ(home_lon, 8.551234);
    EXPECT_FLOAT_EQ(home_alt, 512.75f);

    // 4. Armed: global position updates, home stays fixed.
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_arming_state() == ArmingState::ARMED; }));

    gpos.lat = 47.402500;
    gpos.lon = 8.552500;
    gpos.alt = 527.0f;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        double cur_lat = 0.0, cur_lon = 0.0;
        float cur_alt = 0.0f;
        return state.get_latest_global_position(cur_lat, cur_lon, cur_alt) &&
               std::abs(cur_lat - 47.402500) < 1e-6;
    }));
    EXPECT_TRUE(state.get_home(home_lat, home_lon, home_alt));
    EXPECT_DOUBLE_EQ(home_lat, 47.401234);
    EXPECT_DOUBLE_EQ(home_lon, 8.551234);
    EXPECT_FLOAT_EQ(home_alt, 512.75f);
}

TEST(DroneStatePositionPathTest, LocalPositionVelocityAndYawValidity) {
    auto node = std::make_shared<rclcpp::Node>("test_lpos_path_node");
    DroneState state(node.get(), "/test_lpos_px4/fmu/", "test_lpos_drone");

    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_lpos_px4/fmu/out/vehicle_local_position", rclcpp::QoS(1).best_effort());

    float x = 0.0f, y = 0.0f, z = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;

    // 1. xy_valid=false, z_valid=true; v_xy_valid=true, v_z_valid=false:
    //    position false with values stored, yaw NaN, velocity false with values stored.
    px4_msgs::msg::VehicleLocalPosition lpos{};
    lpos.xy_valid = false;
    lpos.z_valid = true;
    lpos.v_xy_valid = true;
    lpos.v_z_valid = false;
    lpos.x = 12.5f;
    lpos.y = -7.25f;
    lpos.z = -15.0f;
    lpos.vx = 1.5f;
    lpos.vy = -0.5f;
    lpos.vz = 0.25f;
    lpos.heading = 1.1f;
    lpos_pub->publish(lpos);
    ASSERT_TRUE(spin_until(node, [&]() { return !state.is_local_position_stale(); }));

    EXPECT_FALSE(state.get_latest_local_position(x, y, z));
    EXPECT_FLOAT_EQ(x, 12.5f);
    EXPECT_FLOAT_EQ(y, -7.25f);
    EXPECT_FLOAT_EQ(z, -15.0f);
    EXPECT_TRUE(std::isnan(state.get_latest_local_yaw()));
    EXPECT_FALSE(state.get_latest_local_velocity(vx, vy, vz));
    EXPECT_FLOAT_EQ(vx, 1.5f);
    EXPECT_FLOAT_EQ(vy, -0.5f);
    EXPECT_FLOAT_EQ(vz, 0.25f);

    // 2. xy_valid=true, z_valid=false; v_xy_valid=false, v_z_valid=true:
    //    position still false, yaw now returns heading, velocity still false.
    lpos.xy_valid = true;
    lpos.z_valid = false;
    lpos.v_xy_valid = false;
    lpos.v_z_valid = true;
    lpos.x = 14.0f;
    lpos.y = -8.0f;
    lpos.z = -16.0f;
    lpos.vx = 2.0f;
    lpos.vy = -1.0f;
    lpos.vz = 0.5f;
    lpos.heading = 0.65f;
    lpos_pub->publish(lpos);
    ASSERT_TRUE(spin_until(node, [&]() { return !std::isnan(state.get_latest_local_yaw()); }));

    EXPECT_FALSE(state.get_latest_local_position(x, y, z));
    EXPECT_FLOAT_EQ(x, 14.0f);
    EXPECT_FLOAT_EQ(y, -8.0f);
    EXPECT_FLOAT_EQ(z, -16.0f);
    EXPECT_FLOAT_EQ(state.get_latest_local_yaw(), 0.65f);
    EXPECT_FALSE(state.get_latest_local_velocity(vx, vy, vz));
    EXPECT_FLOAT_EQ(vx, 2.0f);
    EXPECT_FLOAT_EQ(vy, -1.0f);
    EXPECT_FLOAT_EQ(vz, 0.5f);

    // 3. Both xy_valid && z_valid and v_xy_valid && v_z_valid: all getters valid with stored values.
    lpos.xy_valid = true;
    lpos.z_valid = true;
    lpos.v_xy_valid = true;
    lpos.v_z_valid = true;
    lpos.x = 22.0f;
    lpos.y = -11.0f;
    lpos.z = -30.5f;
    lpos.vx = 3.25f;
    lpos.vy = -1.75f;
    lpos.vz = -0.5f;
    lpos.heading = -0.85f;
    lpos_pub->publish(lpos);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_latest_local_position(x, y, z); }));

    EXPECT_FLOAT_EQ(x, 22.0f);
    EXPECT_FLOAT_EQ(y, -11.0f);
    EXPECT_FLOAT_EQ(z, -30.5f);
    EXPECT_FLOAT_EQ(state.get_latest_local_yaw(), -0.85f);
    EXPECT_TRUE(state.get_latest_local_velocity(vx, vy, vz));
    EXPECT_FLOAT_EQ(vx, 3.25f);
    EXPECT_FLOAT_EQ(vy, -1.75f);
    EXPECT_FLOAT_EQ(vz, -0.5f);
}

TEST(DroneStatePositionPathTest, LocalPositionSnapshotConsistency) {
    auto state_node = std::make_shared<rclcpp::Node>("test_snapshot_state_node");
    auto pub_node = std::make_shared<rclcpp::Node>("test_snapshot_pub_node");
    DroneState state(state_node.get(), "/test_snap_px4/fmu/", "test_snap_drone");

    auto lpos_pub = pub_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_snap_px4/fmu/out/vehicle_local_position", rclcpp::QoS(10).best_effort());

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(state_node);
    std::thread spin_thread([&exec]() { exec.spin(); });

    struct ExecutorStopper {
        rclcpp::executors::MultiThreadedExecutor& exec;
        std::thread& thread;
        ~ExecutorStopper() {
            exec.cancel();
            if (thread.joinable()) {
                thread.join();
            }
        }
    } stopper{exec, spin_thread};

    const auto match_deadline = std::chrono::steady_clock::now() + 2s;
    while (lpos_pub->get_subscription_count() == 0 &&
           std::chrono::steady_clock::now() < match_deadline) {
        std::this_thread::sleep_for(5ms);
    }
    ASSERT_GT(lpos_pub->get_subscription_count(), 0u);

    size_t successful_reads = 0;
    size_t mismatches = 0;
    float first_bad_x = 0.0f, first_bad_y = 0.0f, first_bad_z = 0.0f;

    for (int k = 1; k <= 2000; ++k) {
        px4_msgs::msg::VehicleLocalPosition msg{};
        msg.xy_valid = true;
        msg.z_valid = true;
        msg.v_xy_valid = true;
        msg.v_z_valid = true;
        const float v = static_cast<float>(k);
        msg.x = v;
        msg.y = v;
        msg.z = v;
        msg.vx = v;
        msg.vy = v;
        msg.vz = v;
        msg.heading = 0.5f;
        lpos_pub->publish(msg);

        for (int r = 0; r < 25; ++r) {
            float rx = 0.0f, ry = 0.0f, rz = 0.0f;
            if (state.get_latest_local_position(rx, ry, rz)) {
                ++successful_reads;
                if (rx != ry || ry != rz) {
                    if (mismatches == 0) {
                        first_bad_x = rx;
                        first_bad_y = ry;
                        first_bad_z = rz;
                    }
                    ++mismatches;
                }
            }
            if (r == 12) {
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
        }
    }

    EXPECT_GT(successful_reads, 0u);
    EXPECT_EQ(mismatches, 0u) << "Torn snapshot observed: x=" << first_bad_x
                              << " y=" << first_bad_y << " z=" << first_bad_z
                              << " (total mismatches=" << mismatches << " / " << successful_reads << ")";
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
