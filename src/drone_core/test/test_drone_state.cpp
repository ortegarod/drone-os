#include "drone_core/utils/px4_topic.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <chrono>
#include <map>
#include <memory>
#include <thread>

#include "drone_core/drone_state.hpp"
#include "drone_core/utils/state_enums.hpp"
#include <drone_interfaces/msg/drone_state.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/arming_check_reply.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/unregister_ext_component.hpp>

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
        "/test_px4/fmu/out/vehicle_gps_position" + drone_core::px4_topic_suffix<px4_msgs::msg::SensorGps>(), rclcpp::QoS(1).best_effort());
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());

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
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_MITIGATED;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_MITIGATED;
    gps_pub->publish(gps);

    ASSERT_TRUE(spin_until(node, [&]() { return latest.gps_fix_type == "3D"; }));
    EXPECT_EQ(latest.gps_satellites_used, 12u);
    EXPECT_NEAR(latest.gps_accuracy_horizontal, 0.85f, 1e-4f);
    EXPECT_NEAR(latest.gps_accuracy_vertical, 1.65f, 1e-4f);
    EXPECT_NEAR(latest.gps_hdop, 0.68f, 1e-4f);
    EXPECT_NEAR(latest.gps_vdop, 1.05f, 1e-4f);
    EXPECT_TRUE(latest.gps_jamming_detected);
    EXPECT_TRUE(latest.gps_spoofing_detected);

    // Simulate GPS loss + PX4 NAVIGATION_STATE_DESCEND (12) with barometer z_valid=true, xy_valid=false.
    gps.fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_NONE;
    gps.satellites_used = 0;
    gps.eph = NAN;
    gps.epv = INFINITY;
    gps.hdop = 100.0f;
    gps.vdop = 100.0f;
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_OK;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_OK;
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

// PX4 refuses arming while a just-registered external check hasn't answered, and when a check answers "no"; neither
// shows in vehicle_status or failsafe_flags. drone_state must name it, so can_arm=false never comes without a reason.
TEST(DroneStateBridgeTest, NamesExternalArmingCheckRefusals) {
    auto node = std::make_shared<rclcpp::Node>("test_drone_state_extcheck");
    DroneState state(node.get(), "/test_px4x/fmu/", "test_dronex");
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4x/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto reg_pub = node->create_publisher<px4_msgs::msg::RegisterExtComponentReply>(
        "/test_px4x/fmu/out/register_ext_component_reply" + drone_core::px4_topic_suffix<px4_msgs::msg::RegisterExtComponentReply>(), rclcpp::QoS(1).best_effort());
    auto reply_pub = node->create_publisher<px4_msgs::msg::ArmingCheckReply>(
        "/test_px4x/fmu/in/arming_check_reply" + drone_core::px4_topic_suffix<px4_msgs::msg::ArmingCheckReply>(), rclcpp::QoS(1).best_effort());
    auto unreg_pub = node->create_publisher<px4_msgs::msg::UnregisterExtComponent>(
        "/test_px4x/fmu/in/unregister_ext_component" + drone_core::px4_topic_suffix<px4_msgs::msg::UnregisterExtComponent>(), rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest;
    auto sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_dronex/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; });
    auto has = [&](const std::string& s) {
        return std::find(latest.critical_failures.begin(), latest.critical_failures.end(), s) !=
               latest.critical_failures.end();
    };
    const std::string waiting = "External arming check DAA_PATROL just registered: PX4 refuses arming until its first reply";
    const std::string refuses = "External arming check DAA_PATROL refuses arming";
    auto status = [&](bool pass) {
        px4_msgs::msg::VehicleStatus st{};
        st.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        st.pre_flight_checks_pass = pass;
        status_pub->publish(st);
    };
    auto reply = [&](bool can_arm) {
        px4_msgs::msg::ArmingCheckReply r{};
        r.registration_id = 4;
        r.can_arm_and_run = can_arm;
        reply_pub->publish(r);
    };
    ASSERT_TRUE(spin_until(node, [&]() { status(true); return latest.can_arm; }, 3000ms));

    px4_msgs::msg::RegisterExtComponentReply reg{};
    std::strncpy(reinterpret_cast<char*>(reg.name.data()), "DAA_PATROL", reg.name.size() - 1);
    reg.success = true;
    reg.arming_check_id = 4;
    reg.mode_id = -1;
    EXPECT_TRUE(spin_until(node, [&]() { reg_pub->publish(reg); status(false); return !latest.can_arm && has(waiting); },
                           3000ms));
    EXPECT_TRUE(spin_until(node, [&]() { reply(true); status(true); return latest.can_arm && !has(waiting); }, 3000ms));
    EXPECT_TRUE(spin_until(node, [&]() { reply(false); status(false); return !latest.can_arm && has(refuses); }, 3000ms));
    EXPECT_FALSE(has(waiting));
    px4_msgs::msg::UnregisterExtComponent u{};
    std::strncpy(reinterpret_cast<char*>(u.name.data()), "DAA_PATROL", u.name.size() - 1);
    u.arming_check_id = 4;
    EXPECT_TRUE(spin_until(node, [&]() { unreg_pub->publish(u); status(false); return !latest.can_arm && !has(refuses); },
                           3000ms));
}

// 1. When drone_core starts concurrently with or after drone_patrol/drone_landing, it misses the one-shot
//    RegisterExtComponentReply; a refusing ArmingCheckReply must still be named rather than falling back to the generic
//    "PX4 pre-flight checks failing..." message.
// 2. When PX4 silently drops a stalled plain check (valid_registrations_mask clears its bit with no UnregisterExtComponent,
//    externalChecks.cpp:279-283), drone_state must prune that registration so a later unrelated pre-arm failure does not
//    falsely blame the dead check.
TEST(DroneStateBridgeTest, TracksPreExistingExternalChecksAndPrunesDroppedMaskBits) {
    auto node = std::make_shared<rclcpp::Node>("test_drone_state_extmask");
    DroneState state(node.get(), "/test_px4m/fmu/", "test_dronem");
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4m/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto req_pub = node->create_publisher<px4_msgs::msg::ArmingCheckRequest>(
        "/test_px4m/fmu/out/arming_check_request" + drone_core::px4_topic_suffix<px4_msgs::msg::ArmingCheckRequest>(), rclcpp::QoS(1).best_effort());
    auto reg_pub = node->create_publisher<px4_msgs::msg::RegisterExtComponentReply>(
        "/test_px4m/fmu/out/register_ext_component_reply" + drone_core::px4_topic_suffix<px4_msgs::msg::RegisterExtComponentReply>(), rclcpp::QoS(1).best_effort());
    auto reply_pub = node->create_publisher<px4_msgs::msg::ArmingCheckReply>(
        "/test_px4m/fmu/in/arming_check_reply" + drone_core::px4_topic_suffix<px4_msgs::msg::ArmingCheckReply>(), rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest;
    auto sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_dronem/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; });
    auto has = [&](const std::string& s) {
        return std::find(latest.critical_failures.begin(), latest.critical_failures.end(), s) !=
               latest.critical_failures.end();
    };
    auto status = [&](bool pass) {
        px4_msgs::msg::VehicleStatus st{};
        st.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        st.pre_flight_checks_pass = pass;
        status_pub->publish(st);
    };
    auto mask = [&](uint32_t m) {
        px4_msgs::msg::ArmingCheckRequest req{};
        req.valid_registrations_mask = m;
        req_pub->publish(req);
    };
    auto reply = [&](uint8_t id, bool can_arm) {
        px4_msgs::msg::ArmingCheckReply r{};
        r.registration_id = id;
        r.can_arm_and_run = can_arm;
        reply_pub->publish(r);
    };

    // Part 1: Check id 2 registered before DroneState started -> ArmingCheckReply(id=2, false) is still named.
    const std::string refuses_unseen = "External arming check #2 refuses arming";
    EXPECT_TRUE(spin_until(node, [&]() {
        mask(1u << 2);
        reply(2, false);
        status(false);
        return !latest.can_arm && has(refuses_unseen);
    }, 3000ms));

    // Part 2: Registered check DAA_PATROL (id=4) refuses arming, then PX4 drops id=4 (mask clears bit 4, bit 5 replaces it).
    px4_msgs::msg::RegisterExtComponentReply reg{};
    std::strncpy(reinterpret_cast<char*>(reg.name.data()), "DAA_PATROL", reg.name.size() - 1);
    reg.success = true;
    reg.arming_check_id = 4;
    reg.mode_id = -1;
    const std::string refuses_named = "External arming check DAA_PATROL refuses arming";
    EXPECT_TRUE(spin_until(node, [&]() {
        reg_pub->publish(reg);
        mask(1u << 4);
        reply(4, false);
        status(false);
        return !latest.can_arm && has(refuses_named) && !has(refuses_unseen);
    }, 3000ms));

    // PX4 drops slot 4 silently (no UnregisterExtComponent); slot 5 answers true, while an unrelated PX4 check fails.
    EXPECT_TRUE(spin_until(node, [&]() {
        mask(1u << 5);
        reply(5, true);
        status(false);
        return !latest.can_arm && !has(refuses_named);
    }, 3000ms));
}

// PX4 refuses arming after EKF2's emergency yaw reset (cs_mag_fault: "Compass needs calibration - Land now!", seen in
// SITL) and for its sensor checks, all reported to drone_core only as pre_flight_checks_pass=false. can_arm=false must
// still come with a reason: the estimator fault by name, else a generic one.
TEST(DroneStateBridgeTest, NamesEstimatorFaultRefusalAndNeverRefusesWithoutAReason) {
    auto node = std::make_shared<rclcpp::Node>("test_drone_state_estfault");
    DroneState state(node.get(), "/test_px4e/fmu/", "test_dronee");
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4e/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto flags_pub = node->create_publisher<px4_msgs::msg::EstimatorStatusFlags>(
        "/test_px4e/fmu/out/estimator_status_flags" + drone_core::px4_topic_suffix<px4_msgs::msg::EstimatorStatusFlags>(), rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest;
    auto sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_dronee/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; });
    auto has = [&](const std::string& prefix) {
        return std::any_of(latest.critical_failures.begin(), latest.critical_failures.end(),
                           [&](const std::string& f) { return f.rfind(prefix, 0) == 0; });
    };
    const std::string compass = "EKF2 compass fault: PX4 stopped using the compass and refuses arming";
    const std::string generic = "PX4 pre-flight checks failing";
    auto status = [&](bool pass) {
        px4_msgs::msg::VehicleStatus st{};
        st.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        st.pre_flight_checks_pass = pass;
        status_pub->publish(st);
    };
    auto flags = [&](bool mag_fault) {
        px4_msgs::msg::EstimatorStatusFlags f{};
        f.cs_tilt_align = f.cs_yaw_align = f.cs_gnss_pos = true;
        f.cs_mag_fault = mag_fault;
        flags_pub->publish(f);
    };
    ASSERT_TRUE(spin_until(node, [&]() { status(true); flags(false); return latest.can_arm; }, 3000ms));
    EXPECT_FALSE(has(generic));

    // a refusal drone_core can't attribute: never without a reason
    EXPECT_TRUE(spin_until(node, [&]() { status(false); flags(false); return !latest.can_arm && has(generic); },
                           3000ms));
    // EKF2's compass fault: named, and the generic reason goes
    EXPECT_TRUE(spin_until(node, [&]() { status(false); flags(true); return has(compass) && !has(generic); }, 3000ms));
    EXPECT_FALSE(latest.can_arm);
    // PX4 passes again: no reason left over
    EXPECT_TRUE(spin_until(node, [&]() { status(true); flags(false); return latest.can_arm; }, 3000ms));
    EXPECT_FALSE(has(compass));
    EXPECT_FALSE(has(generic));
}

// PX4 data stops (uXRCE-DDS link down): drone_core keeps publishing at 10 Hz, so every field it took from PX4 must
// stop looking current within PX4_DATA_STALE_NS, say why, and never leave can_arm true.
TEST(DroneStateBridgeTest, Px4DataStopsMarksStatusStaleAndCanArmFalse) {
    auto node = std::make_shared<rclcpp::Node>("test_drone_state_px4_stale");
    DroneState state(node.get(), "/test_px4s/fmu/", "test_drones");
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_px4s/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto flags_pub = node->create_publisher<px4_msgs::msg::FailsafeFlags>(
        "/test_px4s/fmu/out/failsafe_flags" + drone_core::px4_topic_suffix<px4_msgs::msg::FailsafeFlags>(), rclcpp::QoS(1).best_effort());
    auto battery_pub = node->create_publisher<px4_msgs::msg::BatteryStatus>(
        "/test_px4s/fmu/out/battery_status" + drone_core::px4_topic_suffix<px4_msgs::msg::BatteryStatus>(), rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest;
    auto sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_drones/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; });
    auto px4_sends = [&]() {
        px4_msgs::msg::VehicleStatus st{};
        st.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        st.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        st.pre_flight_checks_pass = true;
        status_pub->publish(st);
        flags_pub->publish(px4_msgs::msg::FailsafeFlags{});
        px4_msgs::msg::BatteryStatus b{};
        b.voltage_v = 16.0f;
        b.remaining = 0.9f;
        battery_pub->publish(b);
    };
    auto stale_named = [&]() {
        return std::any_of(latest.critical_failures.begin(), latest.critical_failures.end(),
                           [](const std::string& f) { return f.find("PX4 data stale: vehicle_status") == 0; });
    };
    ASSERT_TRUE(spin_until(node, [&]() {
        px4_sends();
        return latest.can_arm && latest.nav_state == "AUTO_LOITER" && latest.battery_valid;
    }, 3000ms));
    EXPECT_EQ(latest.arming_state, "DISARMED");
    EXPECT_EQ(latest.landing_state, "LANDED");
    EXPECT_FALSE(stale_named());
    EXPECT_TRUE(state.get_health().status_valid);

    // PX4 stops: within 1.5 s (+ one 100 ms publish period) the status says so
    const auto stopped = std::chrono::steady_clock::now();
    ASSERT_TRUE(spin_until(node, [&]() { return !latest.can_arm; }, 4000ms));
    const double took_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - stopped).count();
    EXPECT_GE(took_s, 1.3);
    EXPECT_LE(took_s, 1.8);
    ASSERT_TRUE(spin_until(node, [&]() { return stale_named(); }, 500ms));
    EXPECT_EQ(latest.arming_state, "DISARMED");   // last reported, marked not current by px4_data_problem
    EXPECT_EQ(latest.landing_state, "UNKNOWN");
    EXPECT_FALSE(latest.landed_state_valid);
    EXPECT_EQ(latest.geofence_status, "UNKNOWN");
    EXPECT_FALSE(latest.home_position_valid);
    EXPECT_FALSE(state.get_health().status_valid);
    EXPECT_FALSE(state.get_health().flags_valid);
    EXPECT_NE(latest.px4_data_problem.find("vehicle_status"), std::string::npos);
    EXPECT_NE(latest.px4_data_problem.find("failsafe_flags"), std::string::npos);
    EXPECT_GT(latest.px4_data_age_s, 1.5f);
    // battery_status is bridged at 1 Hz on PX4 v1.18 (dds_topics.yaml:21-23): stale after 3 s
    ASSERT_TRUE(spin_until(node, [&]() {
        return latest.px4_data_problem.find("battery_status") != std::string::npos;
    }, 2500ms));
    EXPECT_FALSE(latest.battery_valid);
    EXPECT_EQ(latest.battery_warning, "UNKNOWN");

    // PX4 data back: current again
    ASSERT_TRUE(spin_until(node, [&]() { px4_sends(); return latest.can_arm && latest.px4_data_problem.empty(); },
                           3000ms));
    EXPECT_FALSE(stale_named());
    EXPECT_EQ(latest.nav_state, "AUTO_LOITER");
    EXPECT_GE(latest.px4_data_age_s, 0.0f);
    EXPECT_LT(latest.px4_data_age_s, 0.5f);
}

TEST(DroneStateBridgeTest, CompassHeadingInvalidWhenNotGoodOrStale) {
    auto node = std::make_shared<rclcpp::Node>("test_compass_validity_node");
    DroneState state(node.get(), "/test_cmp_px4/fmu/", "test_cmp_drone");

    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_cmp_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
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
        "/test_gpos_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/test_gpos_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_arming_state() == ArmingState::DISARMED; }));

    double lat = 0.0, lon = 0.0;
    float alt = 0.0f;

    // 1. eph above threshold (5.0 m): values are stored, but global position is invalid.
    px4_msgs::msg::VehicleGlobalPosition gpos{};
    gpos.lat_lon_valid = gpos.alt_valid = true;   // PX4 v1.18 publishes invalid ones too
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

    // 3. Good message (eph < 5.0, epv < 10.0, !dead_reckoning): valid with published values. Global position never
    //    sets Home (PX4's home_position is the only source).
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

    // 4. PX4 v1.18 says invalid (lat_lon_valid / alt_valid false, EKF2.cpp:1326-1341) despite good eph/epv: invalid.
    gpos.lat_lon_valid = false;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return state.get_position_fix_state() == PositionFixState::ALT_VALID;
    }));
    EXPECT_FALSE(state.get_latest_global_position(lat, lon, alt));
    gpos.lat_lon_valid = true;
    gpos.alt_valid = false;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() {
        return state.get_position_fix_state() == PositionFixState::LAT_LON_VALID;
    }));
    gpos.alt_valid = true;
    gpos_pub->publish(gpos);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_latest_global_position(lat, lon, alt); }));
    EXPECT_FALSE(state.get_home().valid);

    // 4. Armed: global position updates.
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
    EXPECT_FALSE(state.get_home().valid);
}

TEST(DroneStatePositionPathTest, LocalPositionVelocityAndYawValidity) {
    auto node = std::make_shared<rclcpp::Node>("test_lpos_path_node");
    DroneState state(node.get(), "/test_lpos_px4/fmu/", "test_lpos_drone");

    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/test_lpos_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());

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
        "/test_snap_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(10).best_effort());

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

// Landed state from PX4's land detector (vehicle_land_detected, bridged by PX4 v1.18) + vehicle_status.
class LandedStateTest : public ::testing::Test {
protected:
    void SetUp() override {
        static int seq = 0;
        const std::string id = std::to_string(++seq);
        node = std::make_shared<rclcpp::Node>("test_landed_" + id);
        ns = "/t_land" + id + "_px4/fmu/";
        state = std::make_unique<DroneState>(node.get(), ns, "t_land" + id);
        status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(
            drone_core::px4_topic<px4_msgs::msg::VehicleStatus>(ns, "out/vehicle_status"), rclcpp::QoS(1).best_effort());
        flags_pub = node->create_publisher<px4_msgs::msg::VehicleLandDetected>(
            drone_core::px4_topic<px4_msgs::msg::VehicleLandDetected>(ns, "out/vehicle_land_detected"),
            rclcpp::QoS(1).best_effort());
        state_sub = node->create_subscription<drone_interfaces::msg::DroneState>(
            "/t_land" + id + "/drone_state", rclcpp::QoS(10).best_effort(),
            [this](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; got = true; });
    }
    void status(bool armed, uint64_t takeoff_time, uint8_t disarm_reason = 0) {
        px4_msgs::msg::VehicleStatus vs{};
        vs.arming_state = armed ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
                                : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        vs.takeoff_time = takeoff_time;
        vs.latest_disarming_reason = disarm_reason;
        status_pub->publish(vs);
    }
    void flags(bool in_air) {
        px4_msgs::msg::VehicleLandDetected m{};
        m.landed = !in_air;
        flags_pub->publish(m);
    }
    bool wait_for(LandingState want) {
        return spin_until(node, [&]() { return state->get_landing_state() == want; });
    }
    rclcpp::Node::SharedPtr node;
    std::string ns;
    std::unique_ptr<DroneState> state;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr flags_pub;
    rclcpp::Subscription<drone_interfaces::msg::DroneState>::SharedPtr state_sub;
    drone_interfaces::msg::DroneState latest;
    bool got = false;
};

TEST_F(LandedStateTest, NoStatusIsUnknown) {
    EXPECT_EQ(state->get_landing_state(), LandingState::UNKNOWN);
    EXPECT_NE(state->landed_state_problem().find("no vehicle_status"), std::string::npos);
    ASSERT_TRUE(spin_until(node, [&]() { return got; }));
    EXPECT_EQ(latest.landing_state, "UNKNOWN");
    EXPECT_FALSE(latest.landed_state_valid);
    EXPECT_EQ(latest.landed_source, "vehicle_land_detected");
}

TEST_F(LandedStateTest, DisarmedIsLanded) {
    status(false, 0);
    ASSERT_TRUE(wait_for(LandingState::LANDED));   // no flags needed: PX4 reports landed whenever disarmed
    EXPECT_EQ(state->landed_state_problem(), "");
}

TEST_F(LandedStateTest, ArmedNotTakenOffIsOnGround) {
    flags(false);
    status(true, 0);
    ASSERT_TRUE(wait_for(LandingState::ON_GROUND));
}

TEST_F(LandedStateTest, TouchdownBeforeAutoDisarmIsLanded) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    flags(false);   // PX4 land detector: landed; still armed until COM_DISARM_LAND
    ASSERT_TRUE(wait_for(LandingState::LANDED));
    status(true, 1000);
    spin_until(node, [&]() { return false; }, 100ms);
    EXPECT_EQ(state->get_landing_state(), LandingState::LANDED);
    ASSERT_TRUE(spin_until(node, [&]() { return got && latest.landing_state == "LANDED"; }));
    EXPECT_TRUE(latest.landed_state_valid);
}

TEST_F(LandedStateTest, InAirIsAirborneEvenIfTakeoffTimeZero) {
    flags(true);   // e.g. hand launch: land detector in air before commander's takeoff detection
    status(true, 0);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
}

TEST_F(LandedStateTest, ArmedWithoutLandDetectedIsUnknown) {
    status(true, 1000);
    spin_until(node, [&]() { return false; }, 200ms);
    EXPECT_EQ(state->get_landing_state(), LandingState::UNKNOWN);
    EXPECT_NE(state->landed_state_problem().find("PX4 landed state unknown: no vehicle_land_detected received"),
              std::string::npos) << state->landed_state_problem();
}

TEST_F(LandedStateTest, StaleFlagsAfter3sIsUnknown) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    // vehicle_status keeps coming (it has its own 1.5 s staleness): only the land detector input goes stale
    ASSERT_TRUE(spin_until(node, [&]() {
        status(true, 1000);
        return state->get_landing_state() == LandingState::UNKNOWN;
    }, 3500ms));
    EXPECT_NE(state->landed_state_problem().find("vehicle_land_detected stale"), std::string::npos)
        << state->landed_state_problem();
    ASSERT_TRUE(spin_until(node, [&]() { status(true, 1000); return got && latest.landing_state == "UNKNOWN"; }));
    EXPECT_FALSE(latest.landed_state_valid);
    flags(true);   // input back: known again at once
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
}

TEST_F(LandedStateTest, DisarmedInAirLatchesOnDisarmWhileInAirAndClearsOnArm) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    EXPECT_FALSE(state->disarmed_in_air());
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_KILL_SWITCH);
    ASSERT_TRUE(spin_until(node, [&]() { return state->disarmed_in_air(); }));
    EXPECT_EQ(state->last_disarm_reason(), "KILL_SWITCH");
    EXPECT_EQ(state->get_landing_state(), LandingState::LANDED);   // PX4's view: disarmed = landed
    ASSERT_TRUE(spin_until(node, [&]() { return got && latest.disarmed_in_air; }));
    EXPECT_EQ(latest.last_disarm_reason, "KILL_SWITCH");
    flags(false);   // land detector reports landed once disarmed; the latch stays
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_KILL_SWITCH);
    spin_until(node, [&]() { return false; }, 200ms);
    EXPECT_TRUE(state->disarmed_in_air());
    status(true, 0);   // re-arm clears it
    ASSERT_TRUE(spin_until(node, [&]() { return !state->disarmed_in_air(); }));
}

TEST_F(LandedStateTest, DisarmedInAirNotLatchedAfterNormalLanding) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    flags(false);
    ASSERT_TRUE(wait_for(LandingState::LANDED));
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_LANDING);
    ASSERT_TRUE(spin_until(node, [&]() { return state->last_disarm_reason() == "LANDING"; }));
    EXPECT_FALSE(state->disarmed_in_air());
}

TEST(DroneStateEnumsTest, DisarmReasonNamesFollowPx4CommanderValues) {
    // PX4 v1.18 Commander writes arm_disarm_reason_t, asserted equal to VehicleStatus ARM_DISARM_REASON_*
    // (Commander.cpp:617-637); v1.15.4's 0 and 9-12 (standby, lockdown, failure detector, shutdown, unit test) are gone
    EXPECT_EQ(DroneState::disarm_reason_name(6), "LANDING");
    EXPECT_EQ(DroneState::disarm_reason_name(7), "PREFLIGHT_INACTION");
    EXPECT_EQ(DroneState::disarm_reason_name(8), "KILL_SWITCH");
    EXPECT_EQ(DroneState::disarm_reason_name(9), "REASON_9");
    EXPECT_EQ(DroneState::disarm_reason_name(13), "RC_BUTTON");
    EXPECT_EQ(DroneState::disarm_reason_name(14), "FAILSAFE");
}

TEST_F(LandedStateTest, DisarmedInAirNotLatchedForAutoDisarmJustAfterTouchdown) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    flags(false);
    ASSERT_TRUE(wait_for(LandingState::LANDED));
    status(false, 0, 6);   // the raw value PX4 sends for its auto-disarm after landing (ARM_DISARM_REASON_LANDING)
    ASSERT_TRUE(spin_until(node, [&]() { return state->last_disarm_reason() == "LANDING"; }));
    EXPECT_FALSE(state->disarmed_in_air());
}

TEST_F(LandedStateTest, DisarmedInAirLatchesWhenPx4LandedFlipArrivesBeforeTheDisarm) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    flags(false);   // PX4: landed = !armed, published by EKF2 before the disarm reached us
    ASSERT_TRUE(wait_for(LandingState::LANDED));
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_COMMAND_EXTERNAL);
    ASSERT_TRUE(spin_until(node, [&]() { return state->last_disarm_reason() == "COMMAND_EXTERNAL"; }));
    EXPECT_TRUE(state->disarmed_in_air());
}

TEST_F(LandedStateTest, DisarmedInAirNotLatchedForCommandedDisarmAfterLanding) {
    flags(true);
    status(true, 1000);
    ASSERT_TRUE(wait_for(LandingState::AIRBORNE));
    flags(false);
    ASSERT_TRUE(wait_for(LandingState::LANDED));
    spin_until(node, [&]() { flags(false); return false; }, 800ms);   // on the ground past the window
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_COMMAND_EXTERNAL);
    ASSERT_TRUE(spin_until(node, [&]() { return state->last_disarm_reason() == "COMMAND_EXTERNAL"; }));
    EXPECT_FALSE(state->disarmed_in_air());
}

TEST_F(LandedStateTest, DisarmedInAirLatchesOnForcedStopWhileLandedStateUnknown) {
    status(true, 1000);   // armed, no land detector input: UNKNOWN
    spin_until(node, [&]() { return false; }, 100ms);
    ASSERT_EQ(state->get_landing_state(), LandingState::UNKNOWN);
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_FAILSAFE);
    ASSERT_TRUE(spin_until(node, [&]() { return state->disarmed_in_air(); }));
    EXPECT_EQ(state->last_disarm_reason(), "FAILSAFE");
    // A commanded disarm while unknown is not latched: it is usually a normal one on the ground
    status(true, 1000);
    spin_until(node, [&]() { return false; }, 100ms);
    status(false, 0, px4_msgs::msg::VehicleStatus::ARM_DISARM_REASON_COMMAND_EXTERNAL);
    ASSERT_TRUE(spin_until(node, [&]() { return state->last_disarm_reason() == "COMMAND_EXTERNAL"; }));
    EXPECT_FALSE(state->disarmed_in_air());
}

// EKF2's copy of the landed bit (estimator_status_flags.cs_in_air, the source on PX4 v1.15.4, which didn't bridge
// vehicle_land_detected) is not a landed state source any more.
TEST(LandedStateSourceTest, VehicleLandDetectedIsTheSource) {
    auto node = std::make_shared<rclcpp::Node>("test_landed_vld");
    DroneState state(node.get(), "/t_vld_px4/fmu/", "t_vld");
    EXPECT_EQ(state.landed_source(), "vehicle_land_detected");
    auto status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>("/t_vld_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(),
                                                                           rclcpp::QoS(1).best_effort());
    auto flags_pub = node->create_publisher<px4_msgs::msg::EstimatorStatusFlags>(
        "/t_vld_px4/fmu/out/estimator_status_flags" + drone_core::px4_topic_suffix<px4_msgs::msg::EstimatorStatusFlags>(), rclcpp::QoS(1).best_effort());
    auto ld_pub = node->create_publisher<px4_msgs::msg::VehicleLandDetected>(
        "/t_vld_px4/fmu/out/vehicle_land_detected" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLandDetected>(), rclcpp::QoS(1).best_effort());
    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    px4_msgs::msg::EstimatorStatusFlags f{};
    f.cs_in_air = true;   // ignored
    flags_pub->publish(f);
    spin_until(node, [&]() { return false; }, 200ms);
    EXPECT_EQ(state.get_landing_state(), LandingState::UNKNOWN);
    px4_msgs::msg::VehicleLandDetected ld{};
    ld.landed = false;
    ld_pub->publish(ld);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_landing_state() == LandingState::AIRBORNE; }));
    ld.landed = true;
    ld_pub->publish(ld);
    ASSERT_TRUE(spin_until(node, [&]() { return state.get_landing_state() == LandingState::LANDED; }));
}

// PX4 parameters as DroneState reads them (DroneController::px4_param in the node; a fixed map here).
class Px4ParamStateTest : public ::testing::Test {
protected:
    void SetUp() override {
        static int seq = 0;
        const std::string id = std::to_string(++seq);
        node = std::make_shared<rclcpp::Node>("test_px4param_" + id);
        ns = "/t_prm" + id + "_px4/fmu/";
        state = std::make_unique<DroneState>(node.get(), ns, "t_prm" + id);
        state->set_px4_param_source([this](const std::string& name, double& value) {
            const auto it = params.find(name);
            if (it == params.end()) return false;
            value = it->second;
            return true;
        });
        failsafe_pub = node->create_publisher<px4_msgs::msg::FailsafeFlags>(drone_core::px4_topic<px4_msgs::msg::FailsafeFlags>(ns, "out/failsafe_flags"),
                                                                          rclcpp::QoS(1).best_effort());
        status_pub = node->create_publisher<px4_msgs::msg::VehicleStatus>(drone_core::px4_topic<px4_msgs::msg::VehicleStatus>(ns, "out/vehicle_status"),
                                                                          rclcpp::QoS(1).best_effort());
    }
    // PX4 reports manual_control_signal_lost; returns DroneState's failsafe_reasons once it has the message.
    std::vector<std::string> reasons_with_rc_lost() {
        px4_msgs::msg::FailsafeFlags f{};
        f.manual_control_signal_lost = true;
        f.timestamp = ++stamp;
        failsafe_pub->publish(f);
        DroneState::FailsafeData fd;
        EXPECT_TRUE(spin_until(node, [&]() { return state->get_failsafe_data(fd) && fd.timestamp.nanoseconds() > last_ns; }));
        last_ns = fd.timestamp.nanoseconds();
        critical = fd.critical_failures;
        return state->get_health().failsafe_reasons;
    }
    static bool has(const std::vector<std::string>& v, const std::string& x) {
        return std::find(v.begin(), v.end(), x) != v.end();
    }
    rclcpp::Node::SharedPtr node;
    std::string ns;
    std::unique_ptr<DroneState> state;
    std::map<std::string, double> params;
    rclcpp::Publisher<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_pub;
    std::vector<std::string> critical;
    uint64_t stamp = 0;
    int64_t last_ns = -1;
};

TEST_F(Px4ParamStateTest, RcLostReportedWithComRcInMode3) {
    params["COM_RC_IN_MODE"] = 3;   // PX4 default: RC or joystick
    const auto reasons = reasons_with_rc_lost();
    EXPECT_TRUE(has(reasons, "manual_control_signal_lost"));
    EXPECT_TRUE(has(critical, "Manual control signal lost"));
}

TEST_F(Px4ParamStateTest, RcLostReportedWithSuffixWhenComRcInModeUnknown) {
    const auto reasons = reasons_with_rc_lost();
    EXPECT_TRUE(has(reasons, "manual_control_signal_lost"));
    EXPECT_TRUE(has(critical, "Manual control signal lost (COM_RC_IN_MODE unknown)"));
}

TEST_F(Px4ParamStateTest, RcLostFilteredOnlyWithComRcInMode4) {
    params["COM_RC_IN_MODE"] = 4;   // stick input disabled: PX4 always reports the signal lost and ignores it
    auto reasons = reasons_with_rc_lost();
    EXPECT_FALSE(has(reasons, "manual_control_signal_lost"));
    EXPECT_TRUE(critical.empty());
    params["COM_RC_IN_MODE"] = 0;   // changed in PX4: the next failsafe_flags reports it again
    reasons = reasons_with_rc_lost();
    EXPECT_TRUE(has(reasons, "manual_control_signal_lost"));
}

TEST_F(Px4ParamStateTest, FlightTimeLimitFromComFltTimeMax) {
    EXPECT_EQ(state->get_flight_time_limit(), 0u);   // not reported
    params["COM_FLT_TIME_MAX"] = -1;                 // PX4 default: no limit
    EXPECT_EQ(state->get_flight_time_limit(), 0u);
    params["COM_FLT_TIME_MAX"] = 900;
    EXPECT_EQ(state->get_flight_time_limit(), 900u);
}

TEST_F(Px4ParamStateTest, FlightTimeElapsedFromPx4TakeoffTime) {
    auto send = [&](bool armed, uint64_t takeoff_us, uint64_t now_us) {
        px4_msgs::msg::VehicleStatus vs{};
        vs.arming_state = armed ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
                                : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        vs.takeoff_time = takeoff_us;
        vs.timestamp = now_us;
        status_pub->publish(vs);
    };
    send(true, 0, 50000000);   // armed, not yet taken off
    ASSERT_TRUE(spin_until(node, [&]() { return state->get_arming_state() == ArmingState::ARMED; }));
    EXPECT_EQ(state->get_flight_time_elapsed(), 0u);
    send(true, 60000000, 185500000);   // took off at 60 s PX4 time, now 185.5 s
    ASSERT_TRUE(spin_until(node, [&]() { return state->get_flight_time_elapsed() == 125u; }));
    send(false, 0, 190000000);
    ASSERT_TRUE(spin_until(node, [&]() { return state->get_flight_time_elapsed() == 0u; }));
}

TEST(DroneStateTrafficFieldsTest, PublishesAltitudeEllipsoidAndTrafficState) {
    auto node = std::make_shared<rclcpp::Node>("test_traffic_fields_node");
    DroneState state(node.get(), "/test_tf_px4/fmu/", "test_tf_drone");

    auto gpos_pub = node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/test_tf_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());

    drone_interfaces::msg::DroneState latest{};
    bool got = false;
    auto state_sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/test_tf_drone/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr msg) {
            latest = *msg;
            got = true;
        });

    ASSERT_TRUE(spin_until(node, [&]() { return got; }));
    EXPECT_TRUE(std::isnan(latest.altitude_ellipsoid));
    EXPECT_EQ(latest.traffic_state, "");

    state.set_traffic_state("AVOIDING");
    px4_msgs::msg::VehicleGlobalPosition gpos{};
    gpos.lat_lon_valid = gpos.alt_valid = true;   // PX4 v1.18 publishes invalid ones too
    gpos.lat = 0.01;
    gpos.lon = 0.02;
    gpos.alt = 430.0f;
    gpos.alt_ellipsoid = 400.0f;
    gpos.eph = 1.0f;
    gpos.epv = 1.5f;
    gpos.dead_reckoning = false;
    got = false;
    gpos_pub->publish(gpos);

    ASSERT_TRUE(spin_until(node, [&]() { return got && latest.global_position_valid; }));
    EXPECT_FLOAT_EQ(latest.altitude, 430.0f);
    EXPECT_FLOAT_EQ(latest.altitude_ellipsoid, 400.0f);
    EXPECT_FLOAT_EQ(state.get_latest_altitude_ellipsoid(), 400.0f);
    EXPECT_EQ(latest.traffic_state, "AVOIDING");
}

TEST(DroneStateBatteryTest, FailedOrUnhealthyBatteryIsNamedNotUnknownOrNone) {
    using px4_msgs::msg::BatteryStatus;
    auto node = std::make_shared<rclcpp::Node>("test_battery_fault_node");
    DroneState state(node.get(), "/test_bat/fmu/", "test_bat_drone");
    auto bat_pub = node->create_publisher<BatteryStatus>("/test_bat/fmu/out/battery_status" + drone_core::px4_topic_suffix<px4_msgs::msg::BatteryStatus>(), rclcpp::QoS(1).best_effort());
    auto fs_pub = node->create_publisher<px4_msgs::msg::FailsafeFlags>(
        "/test_bat/fmu/out/failsafe_flags" + drone_core::px4_topic_suffix<px4_msgs::msg::FailsafeFlags>(), rclcpp::QoS(1).best_effort());
    DroneState::BatteryData bd;
    auto warning_is = [&](const char* want) {
        return spin_until(node, [&]() { return state.get_battery_data(bd) && bd.warning == want; });
    };

    // battery_status.warning FAILED / STATE_UNHEALTHY with a healthy charge: named, never "UNKNOWN".
    BatteryStatus bat{};
    bat.voltage_v = 15.8f;
    bat.remaining = 0.9f;
    bat.warning = BatteryStatus::WARNING_FAILED;
    bat_pub->publish(bat);
    EXPECT_TRUE(warning_is("FAILED")) << bd.warning;
    bat.warning = BatteryStatus::STATE_UNHEALTHY;
    bat_pub->publish(bat);
    EXPECT_TRUE(warning_is("UNHEALTHY")) << bd.warning;

    // A fault bit makes PX4 call the battery unhealthy even with warning NONE.
    bat.warning = BatteryStatus::WARNING_NONE;
    bat.faults = 1;
    bat_pub->publish(bat);
    EXPECT_TRUE(warning_is("UNHEALTHY")) << bd.warning;
    bat.faults = 0;
    bat_pub->publish(bat);
    EXPECT_TRUE(warning_is("NONE")) << bd.warning;

    // battery_status says NONE but PX4's failsafe flags say unhealthy / FAILED: the worse one wins.
    px4_msgs::msg::FailsafeFlags fs{};
    fs.battery_unhealthy = true;
    fs_pub->publish(fs);
    EXPECT_TRUE(warning_is("UNHEALTHY")) << bd.warning;
    fs.battery_warning = BatteryStatus::WARNING_FAILED;
    fs_pub->publish(fs);
    EXPECT_TRUE(warning_is("FAILED")) << bd.warning;

    // Cleared by PX4: back to NONE (charging is not a warning in PX4's battery check).
    fs = px4_msgs::msg::FailsafeFlags{};
    fs_pub->publish(fs);
    bat.warning = BatteryStatus::STATE_CHARGING;
    bat_pub->publish(bat);
    EXPECT_TRUE(warning_is("NONE")) << bd.warning;
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
