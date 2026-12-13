#include "drone_core/utils/px4_topic.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "drone_core/drone_controller.hpp"
#include "drone_core/drone_state.hpp"
#include "drone_core/safety_helpers.hpp"
#include "land_detector_stub.hpp"
#include <drone_interfaces/msg/drone_state.hpp>
#include <drone_interfaces/msg/traffic_avoidance.hpp>
#include <drone_interfaces/msg/traffic_conflict.hpp>
#include <drone_interfaces/msg/traffic_status.hpp>
#include <drone_interfaces/srv/goto_location.hpp>
#include <drone_interfaces/srv/mission_control.hpp>
#include <drone_interfaces/srv/orbit.hpp>
#include <drone_interfaces/srv/set_position.hpp>
#include <drone_interfaces/srv/takeoff.hpp>
#include <px4_msgs/msg/home_position.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

namespace {

struct CapturedLog {
    int severity;
    std::string name;
    std::string message;
};

class LogCapture {
public:
    LogCapture() {
        std::lock_guard<std::mutex> lock(mutex());
        entries().clear();
        prev_ = rcutils_logging_get_output_handler();
        rcutils_logging_set_output_handler(&LogCapture::handler);
    }
    ~LogCapture() {
        rcutils_logging_set_output_handler(prev_);
    }
    std::vector<CapturedLog> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex());
        return entries();
    }
    void clear() {
        std::lock_guard<std::mutex> lock(mutex());
        entries().clear();
    }

private:
    static std::mutex& mutex() {
        static std::mutex m;
        return m;
    }
    static std::vector<CapturedLog>& entries() {
        static std::vector<CapturedLog> v;
        return v;
    }
    static void handler(const rcutils_log_location_t* location, int severity, const char* name,
                        rcutils_time_point_value_t timestamp, const char* format, va_list* args) {
        char buf[1024];
        va_list copy;
        va_copy(copy, *args);
        std::vsnprintf(buf, sizeof(buf), format, copy);
        va_end(copy);
        {
            std::lock_guard<std::mutex> lock(mutex());
            entries().push_back({severity, name ? name : "", buf});
        }
        rcutils_logging_console_output_handler(location, severity, name, timestamp, format, args);
    }
    rcutils_logging_output_handler_t prev_{nullptr};
};

class ScopedTempDir {
public:
    ScopedTempDir() {
        char tmpl[] = "/tmp/dc_test_XXXXXX";
        char* d = ::mkdtemp(tmpl);
        if (d) {
            path_ = d;
        }
    }
    ~ScopedTempDir() {
        if (!path_.empty()) {
            for (const std::string& f : files_) {
                ::unlink(f.c_str());
            }
            ::rmdir(path_.c_str());
        }
    }
    const std::string& path() const { return path_; }
    void track_file(const std::string& p) { files_.push_back(p); }

private:
    std::string path_;
    std::vector<std::string> files_;
};

template <typename Pred>
bool spin_nodes_until(const std::vector<rclcpp::Node::SharedPtr>& nodes, Pred pred,
                      std::chrono::milliseconds timeout = 2500ms) {
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    for (const auto& n : nodes) {
        exec.add_node(n);
    }
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
        exec.spin_some();
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    exec.spin_some();
    return pred();
}

}  // namespace

// Pure table-driven tests for choose_traffic_action covering all manoeuvre rows and golden vectors.
TEST(ChooseAction, TableRowsAndGoldenVectors) {
    using namespace drone_core::safety;
    using TA = drone_interfaces::msg::TrafficAvoidance;
    using TC = drone_interfaces::msg::TrafficConflict;
    using VS = px4_msgs::msg::VehicleStatus;

    auto base_airborne = []() {
        TrafficDecisionInput in;
        in.armed = true;
        in.airborne = true;
        in.raw_nav_state = VS::NAVIGATION_STATE_AUTO_LOITER;
        in.has_warning = true;
        in.alt_datum = TC::DATUM_PRESSURE;
        in.rel_alt_m = 0.0f;
        in.vertical_rate_mps = 0.0f;
        in.time_to_loss_of_wc_s = 15.0f;
        in.home_valid = true;
        in.home_alt_amsl = 12.0f;
        in.height_above_home = 30.0f;
        in.floor_known = true;
        in.floor_m = 20.0f;
        return in;
    };

    // Row 1: disarmed or landed -> ALERT_ONLY "on the ground"
    {
        auto in = base_airborne();
        in.armed = false;
        in.airborne = false;
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "on the ground");
    }
    {
        auto in = base_airborne();
        in.armed = true;
        in.airborne = false;
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "on the ground");
    }
    // Row 0: landed state unknown (PX4 data stale) -> ALERT_ONLY naming it, never "on the ground"; no loss action
    {
        auto in = base_airborne();
        in.airborne = false;
        in.landed_state_unknown = "PX4 landed state unknown: vehicle_status stale (2.0 s old)";
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "PX4 landed state unknown: vehicle_status stale (2.0 s old); no manoeuvre sent");
        in.has_warning = false;
        in.surveillance_lost = true;
        in.surveillance_lost_s = 60.0;
        EXPECT_FALSE(choose_traffic_action(in).valid);
    }

    // Row 2: manual pilot modes -> ALERT_ONLY "pilot flying"
    for (uint8_t nav : {VS::NAVIGATION_STATE_MANUAL, VS::NAVIGATION_STATE_ALTCTL, VS::NAVIGATION_STATE_POSCTL,
                        VS::NAVIGATION_STATE_POSITION_SLOW, VS::NAVIGATION_STATE_ACRO, VS::NAVIGATION_STATE_STAB}) {
        auto in = base_airborne();
        in.raw_nav_state = nav;
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "pilot flying");
    }

    // Row 3: PX4 failsafe active -> ALERT_ONLY with failsafe reasons
    {
        auto in = base_airborne();
        in.raw_nav_state = VS::NAVIGATION_STATE_AUTO_RTL;
        in.px4_failsafe = true;
        in.failsafe_reasons = {"gcs_connection_lost", "battery_low"};
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "PX4 failsafe gcs_connection_lost, battery_low has authority");
    }

    // Row 4: landing / terminal modes -> ALERT_ONLY "already landing"
    for (uint8_t nav : {VS::NAVIGATION_STATE_AUTO_LAND, VS::NAVIGATION_STATE_AUTO_PRECLAND,
                        VS::NAVIGATION_STATE_DESCEND, VS::NAVIGATION_STATE_TERMINATION}) {
        auto in = base_airborne();
        in.raw_nav_state = nav;
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(d.action, TA::ACTION_NONE);
        EXPECT_EQ(d.reason, "already landing");
    }

    // Row 5: AUTO_TAKEOFF below floor -> LAND back onto the pad
    {
        auto in = base_airborne();
        in.raw_nav_state = VS::NAVIGATION_STATE_AUTO_TAKEOFF;
        in.height_above_home = 8.0f;
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_START);
        EXPECT_EQ(d.action, TA::ACTION_LAND);
    }

    // Row 6 (and Golden Vector V12): aircraft below by more than datum margin -> HOLD (never descend toward it)
    {
        auto in = base_airborne();
        in.alt_datum = TC::DATUM_PRESSURE;
        in.rel_alt_m = -30.0f;  // V12: -30 m < -15 m pressure margin
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid);
        EXPECT_EQ(d.phase, TA::PHASE_START);
        EXPECT_EQ(d.action, TA::ACTION_HOLD);
        EXPECT_EQ(d.reason, "aircraft below drone");

        // Predicted below at entry (dz(t_entry) = -5 + (-2)*10 = -25 < -15) also holds
        in.rel_alt_m = -5.0f;
        in.vertical_rate_mps = -2.0f;
        in.time_to_loss_of_wc_s = 10.0f;
        const auto d_pred = choose_traffic_action(in);
        EXPECT_EQ(d_pred.action, TA::ACTION_HOLD);

        // HAE margin is 30 m: -25 m is within margin -> DESCEND_HOLD; -35 m -> HOLD
        auto in_hae = base_airborne();
        in_hae.alt_datum = TC::DATUM_HAE;
        in_hae.rel_alt_m = -25.0f;
        EXPECT_EQ(choose_traffic_action(in_hae).action, TA::ACTION_DESCEND_HOLD);
        in_hae.rel_alt_m = -35.0f;
        EXPECT_EQ(choose_traffic_action(in_hae).action, TA::ACTION_HOLD);
    }

    // Row 7 (and Golden Vectors V3 +60 pressure, V6 co-alt, V7 +57.2 HAE, V9 unknown alt, V10/V11):
    // plus non-failsafe AUTO_RTL and external PATROL -> DESCEND_HOLD to home_alt_amsl + floor_m.
    for (uint8_t nav : {VS::NAVIGATION_STATE_AUTO_LOITER, VS::NAVIGATION_STATE_OFFBOARD,
                        VS::NAVIGATION_STATE_AUTO_MISSION, VS::NAVIGATION_STATE_ORBIT,
                        VS::NAVIGATION_STATE_AUTO_RTL, static_cast<uint8_t>(23)}) {
        auto in = base_airborne();
        in.raw_nav_state = nav;
        in.rel_alt_m = 60.0f;  // V3
        const auto d = choose_traffic_action(in);
        ASSERT_TRUE(d.valid) << "nav_state=" << static_cast<int>(nav);
        EXPECT_EQ(d.phase, TA::PHASE_START);
        EXPECT_EQ(d.action, TA::ACTION_DESCEND_HOLD);
        EXPECT_FLOAT_EQ(d.target_alt_amsl_m, 32.0f);
    }
    {
        // V7 HAE +57.2 m and V9 DATUM_UNKNOWN (NaN rel_alt_m) -> DESCEND_HOLD
        auto in_v7 = base_airborne();
        in_v7.alt_datum = TC::DATUM_HAE;
        in_v7.rel_alt_m = 57.2f;
        EXPECT_EQ(choose_traffic_action(in_v7).action, TA::ACTION_DESCEND_HOLD);

        auto in_v9 = base_airborne();
        in_v9.alt_datum = TC::DATUM_UNKNOWN;
        in_v9.rel_alt_m = NAN;
        EXPECT_EQ(choose_traffic_action(in_v9).action, TA::ACTION_DESCEND_HOLD);
    }

    // Row 8: Home invalid, floor unknown, or already <= floor + 2 m -> HOLD with explicit reason
    {
        auto no_home = base_airborne();
        no_home.home_valid = false;
        const auto d1 = choose_traffic_action(no_home);
        EXPECT_EQ(d1.action, TA::ACTION_HOLD);
        EXPECT_EQ(d1.reason, "PX4 Home unknown");

        auto no_floor = base_airborne();
        no_floor.floor_known = false;
        const auto d2 = choose_traffic_action(no_floor);
        EXPECT_EQ(d2.action, TA::ACTION_HOLD);
        EXPECT_EQ(d2.reason, "site floor unknown");

        auto at_floor = base_airborne();
        at_floor.height_above_home = 21.5f;  // <= 20 + 2
        const auto d3 = choose_traffic_action(at_floor);
        EXPECT_EQ(d3.action, TA::ACTION_HOLD);
        EXPECT_EQ(d3.reason, "already at or below site floor");
    }

    // Row 9: Surveillance lost in flight -> immediate ALERT_ONLY; RTL after 10 s in BVLOS mode only
    {
        auto surv = base_airborne();
        surv.has_warning = false;
        surv.surveillance_lost = true;
        surv.surveillance_problem = "traffic feed 7.2 s old";
        surv.surveillance_lost_s = 1.0;
        surv.bvlos_mode = true;
        surv.lost_grace_s = 10.0;
        const auto early = choose_traffic_action(surv);
        EXPECT_EQ(early.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(early.action, TA::ACTION_NONE);

        surv.surveillance_lost_s = 10.0;
        const auto bvlos_rtl = choose_traffic_action(surv);
        EXPECT_EQ(bvlos_rtl.phase, TA::PHASE_START);
        EXPECT_EQ(bvlos_rtl.action, TA::ACTION_RTL);

        surv.bvlos_mode = false;
        const auto vlos_alert = choose_traffic_action(surv);
        EXPECT_EQ(vlos_alert.phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(vlos_alert.action, TA::ACTION_NONE);
    }
}

// No companion data -> onboard_logger_ok=false with reason, regardless of free disk.
TEST(SafetyHelpersTest, ParseParamsJsonReturnsMap) {
    std::map<std::string, double> m;
    ASSERT_TRUE(drone_core::safety::parse_params_map(
        R"({"COM_RC_IN_MODE":4,"BAT_LOW_THR":0.15,"GF_MAX_VER_DIST":-1,"NAME":"text","X":null})", m));
    EXPECT_EQ(m.size(), 3u);
    EXPECT_DOUBLE_EQ(m.at("COM_RC_IN_MODE"), 4.0);
    EXPECT_DOUBLE_EQ(m.at("BAT_LOW_THR"), 0.15);
    EXPECT_DOUBLE_EQ(m.at("GF_MAX_VER_DIST"), -1.0);
    std::string err;
    EXPECT_FALSE(drone_core::safety::parse_params_map("[1,2]", m, &err));
    EXPECT_TRUE(m.empty());
    EXPECT_FALSE(err.empty());
}

// DroneController::px4_param: the live value while the companion data is fresh; nothing once it is gone.
TEST(CapabilitiesTruthTest, Px4ParamFromCompanionStatus) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);
    auto node = std::make_shared<rclcpp::Node>("test_px4_param_node");
    DroneController ctrl(node.get(), "d_prm", "/d_prm_px4/fmu/", 1);
    double v = 0.0;
    EXPECT_FALSE(ctrl.px4_param("COM_RC_IN_MODE", v));
    auto pub = node->create_publisher<std_msgs::msg::String>("/d_prm/px4_companion_status",
                                                             rclcpp::QoS(1).reliable().transient_local());
    std_msgs::msg::String m;
    m.data = R"({"px4_link_ok":true,"px4_params":{"COM_RC_IN_MODE":3,"MPC_XY_CRUISE":5.5}})";
    pub->publish(m);
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { return ctrl.px4_param("COM_RC_IN_MODE", v); }));
    EXPECT_DOUBLE_EQ(v, 3.0);
    ASSERT_TRUE(ctrl.px4_param("MPC_XY_CRUISE", v));
    EXPECT_DOUBLE_EQ(v, 5.5);
    EXPECT_FALSE(ctrl.px4_param("BAT_LOW_THR", v));   // not reported
    m.data = R"({"px4_link_ok":false,"px4_params":null})";
    pub->publish(m);
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { return !ctrl.px4_param("COM_RC_IN_MODE", v); }));
}

TEST(CapabilitiesTruthTest, NoCompanionDataReportsLoggerNotOkWithReason) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_caps_no_comp");
    std::mutex mu;
    std::string latest_caps;
    auto sub = node->create_subscription<std_msgs::msg::String>(
        "/d_nocomp/capabilities", rclcpp::QoS(10).reliable().transient_local(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            latest_caps = msg->data;
        });

    DroneController ctrl(node.get(), "d_nocomp", "/d_nocomp_px4/fmu/", 1);

    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return !latest_caps.empty();
    }));

    YAML::Node doc;
    {
        std::lock_guard<std::mutex> lock(mu);
        doc = YAML::Load(latest_caps);
    }
    EXPECT_FALSE(doc["onboard_logger_ok"].as<bool>());
    ASSERT_TRUE(doc["onboard_logger_reason"]);
    EXPECT_EQ(doc["onboard_logger_reason"].as<std::string>(), "no onboard logger status");
    ASSERT_TRUE(doc["onboard_disk_free_mb"]);
    EXPECT_GT(doc["onboard_disk_free_mb"].as<double>(), 0.0);
    EXPECT_TRUE(doc["px4_params"].IsNull());
    ASSERT_TRUE(doc["px4_params_reason"]);
    EXPECT_FALSE(doc["px4_params_reason"].as<std::string>().empty());
}

// Companion data expires after 15 s (steady_clock), clearing logger, Remote ID freshness, and px4_params.
TEST(CapabilitiesTruthTest, CompanionDataExpiresAfter15SecondsWithReasons) {
    using namespace drone_core::safety;
    const auto t0 = std::chrono::steady_clock::now();
    CompanionData cs;
    std::string err;
    const std::string payload =
        "{\"px4_firmware_version\":\"1.18.0\",\"px4_git_sha\":\"abcdef1234\",\"px4_link_ok\":true,"
        "\"onboard_logger_ok\":true,\"onboard_disk_free_mb\":256.0,\"com_arm_odid\":1,"
        "\"odid_mav_fresh\":true,\"odid_mav_status_ok\":true,"
        "\"px4_params\":{\"NAV_DLL_ACT\":2,\"COM_ARM_ODID\":1}}";
    ASSERT_EQ(parse_companion_json(payload, CompanionData{}, false, 1000.0, t0, cs, err),
              CompanionParseStatus::ACCEPTED);

    // At 15.0 s: still fresh.
    const auto fresh_v = evaluate_companion(cs, t0 + std::chrono::seconds(15));
    const auto fresh_rid = evaluate_remote_id(false, false, false, fresh_v, cs.odid_mav_status_ok, cs.odid_mav_error);
    EXPECT_TRUE(fresh_v.fresh);
    EXPECT_TRUE(fresh_v.onboard_logger_ok);
    EXPECT_EQ(fresh_v.onboard_logger_reason, "");
    EXPECT_TRUE(fresh_v.odid_mav_fresh);
    EXPECT_TRUE(fresh_rid.status_ok);
    EXPECT_FALSE(fresh_v.px4_params_json.empty());
    EXPECT_EQ(fresh_v.px4_firmware_version, "1.18.0");

    // At 16.0 s (> 15 s): expired, even if VehicleStatus previously cached healthy ODID flags.
    const auto stale_v = evaluate_companion(cs, t0 + std::chrono::seconds(16));
    const auto stale_rid = evaluate_remote_id(true, true, true, stale_v, false, "No ODID basic ID");
    EXPECT_FALSE(stale_v.fresh);
    EXPECT_TRUE(stale_v.stale);
    EXPECT_FALSE(stale_v.onboard_logger_ok);
    EXPECT_EQ(stale_v.onboard_logger_reason, "onboard logger status stale (16 s)");
    EXPECT_FALSE(stale_v.odid_mav_fresh);
    EXPECT_FALSE(stale_rid.status_ok);
    EXPECT_EQ(stale_rid.error, "companion status stale (16 s)");
    EXPECT_EQ(stale_rid.com_arm_odid, 0);
    EXPECT_TRUE(stale_v.px4_params_json.empty());
    EXPECT_EQ(stale_v.px4_params_reason, "px4_params stale (16 s)");
    EXPECT_TRUE(stale_v.px4_firmware_version.empty());

    // Partial updates that omit logger/params must not extend their 15 s TTL indefinitely.
    CompanionData partial = cs;
    for (int sec : {5, 10, 15, 20}) {
        CompanionData next;
        ASSERT_EQ(parse_companion_json("{\"px4_link_ok\":true}", partial, false, 1000.0 + sec,
                                       t0 + std::chrono::seconds(sec), next, err),
                  CompanionParseStatus::ACCEPTED);
        partial = next;
    }
    const auto partial_v = evaluate_companion(partial, t0 + std::chrono::seconds(20));
    EXPECT_FALSE(partial_v.onboard_logger_ok);
    EXPECT_EQ(partial_v.onboard_logger_reason, "onboard logger status stale (20 s)");
    EXPECT_TRUE(partial_v.px4_params_json.empty());
    EXPECT_EQ(partial_v.px4_params_reason, "px4_params stale (20 s)");

    // Fresh status reporting onboard_logger_ok=false (PX4 v1.18: SDLOG_BACKEND without the SD card bit) reports
    // false with the reason.
    CompanionData disabled_cs;
    ASSERT_EQ(parse_companion_json(
                  "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"px4_sdlog_mode\":0,\"px4_sdlog_backend\":0}",
                  CompanionData{}, false, 1000.0, t0, disabled_cs, err),
              CompanionParseStatus::ACCEPTED);
    const auto dis_v = evaluate_companion(disabled_cs, t0 + std::chrono::seconds(1));
    EXPECT_FALSE(dis_v.onboard_logger_ok);
    EXPECT_NE(dis_v.onboard_logger_reason.find("SDLOG_BACKEND"), std::string::npos);
    // Logger on (SD card bit set) but not ready: the generic reason
    CompanionData notready_cs;
    ASSERT_EQ(parse_companion_json(
                  "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"px4_sdlog_backend\":1}",
                  CompanionData{}, false, 1000.0, t0, notready_cs, err),
              CompanionParseStatus::ACCEPTED);
    EXPECT_EQ(evaluate_companion(notready_cs, t0 + std::chrono::seconds(1)).onboard_logger_reason,
              "onboard logger reported not ready");
}

// Old companion file (by stamp or by mtime) is ignored.
TEST(CapabilitiesTruthTest, OldCompanionFileByStampAndMtimeIgnored) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    const double wall_now = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    // 1. Fresh mtime, but stamp is 30 s old -> must be ignored.
    const std::string comp_stamp = tmp.path() + "/px4_companion_d_oldstamp.json";
    tmp.track_file(comp_stamp);
    {
        std::ofstream f(comp_stamp);
        f << std::fixed << std::setprecision(3)
          << "{\"px4_firmware_version\":\"1.18.0\",\"px4_link_ok\":true,\"onboard_logger_ok\":true,"
          << "\"odid_mav_fresh\":true,\"odid_mav_status_ok\":true,\"com_arm_odid\":1,"
          << "\"px4_params\":{\"NAV_DLL_ACT\":2},\"stamp\":" << (wall_now - 30.0) << "}";
    }

    auto node1 = std::make_shared<rclcpp::Node>("test_caps_oldstamp");
    std::mutex mu;
    std::string caps1;
    auto sub1 = node1->create_subscription<std_msgs::msg::String>(
        "/d_oldstamp/capabilities", rclcpp::QoS(10).reliable().transient_local(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            caps1 = msg->data;
        });
    DroneController ctrl1(node1.get(), "d_oldstamp", "/d_oldstamp_px4/fmu/", 1);
    ASSERT_TRUE(spin_nodes_until({node1}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return !caps1.empty();
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        YAML::Node doc = YAML::Load(caps1);
        EXPECT_FALSE(doc["onboard_logger_ok"].as<bool>());
        EXPECT_EQ(doc["onboard_logger_reason"].as<std::string>(), "no onboard logger status");
        EXPECT_FALSE(doc["remote_id"]["status_ok"].as<bool>());
        EXPECT_TRUE(doc["px4_params"].IsNull());
    }

    // 2. Fresh stamp, but file mtime is 30 s old -> must be ignored.
    const std::string comp_mtime = tmp.path() + "/px4_companion_d_oldmtime.json";
    tmp.track_file(comp_mtime);
    {
        std::ofstream f(comp_mtime);
        f << std::fixed << std::setprecision(3)
          << "{\"px4_firmware_version\":\"1.18.0\",\"px4_link_ok\":true,\"onboard_logger_ok\":true,"
          << "\"odid_mav_fresh\":true,\"odid_mav_status_ok\":true,\"com_arm_odid\":1,"
          << "\"px4_params\":{\"NAV_DLL_ACT\":2},\"stamp\":" << wall_now << "}";
    }
    struct timespec ts[2];
    const time_t old_sec = static_cast<time_t>(wall_now) - 30;
    ts[0].tv_sec = old_sec;
    ts[0].tv_nsec = 0;
    ts[1].tv_sec = old_sec;
    ts[1].tv_nsec = 0;
    ASSERT_EQ(::utimensat(AT_FDCWD, comp_mtime.c_str(), ts, 0), 0);

    auto node2 = std::make_shared<rclcpp::Node>("test_caps_oldmtime");
    std::string caps2;
    auto sub2 = node2->create_subscription<std_msgs::msg::String>(
        "/d_oldmtime/capabilities", rclcpp::QoS(10).reliable().transient_local(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            caps2 = msg->data;
        });
    DroneController ctrl2(node2.get(), "d_oldmtime", "/d_oldmtime_px4/fmu/", 1);
    ASSERT_TRUE(spin_nodes_until({node2}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return !caps2.empty();
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        YAML::Node doc = YAML::Load(caps2);
        EXPECT_FALSE(doc["onboard_logger_ok"].as<bool>());
        EXPECT_EQ(doc["onboard_logger_reason"].as<std::string>(), "no onboard logger status");
        EXPECT_FALSE(doc["remote_id"]["status_ok"].as<bool>());
        EXPECT_TRUE(doc["px4_params"].IsNull());
    }
}

// px4_link_ok=false treats odid_mav_fresh as false and px4_params as null.
TEST(CapabilitiesTruthTest, Px4LinkNotOkClearsOdidFreshAndPx4Params) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_caps_linkbad");
    std::mutex mu;
    std::string latest_caps;
    auto sub = node->create_subscription<std_msgs::msg::String>(
        "/d_linkbad/capabilities", rclcpp::QoS(10).reliable().transient_local(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            latest_caps = msg->data;
        });
    auto comp_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_linkbad/px4_companion_status", rclcpp::QoS(1).reliable().transient_local());

    DroneController ctrl(node.get(), "d_linkbad", "/d_linkbad_px4/fmu/", 1);

    std_msgs::msg::String m;
    m.data = "{\"px4_link_ok\":false,\"onboard_logger_ok\":true,\"onboard_disk_free_mb\":128.0,"
             "\"odid_mav_fresh\":true,\"odid_mav_status_ok\":true,\"com_arm_odid\":1,"
             "\"px4_params\":{\"NAV_DLL_ACT\":2}}";
    comp_pub->publish(m);

    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        if (latest_caps.empty()) return false;
        YAML::Node doc = YAML::Load(latest_caps);
        return std::fabs(doc["onboard_disk_free_mb"].as<double>() - 128.0) < 0.2;
    }));

    YAML::Node doc;
    {
        std::lock_guard<std::mutex> lock(mu);
        doc = YAML::Load(latest_caps);
    }
    EXPECT_TRUE(doc["onboard_logger_ok"].as<bool>());
    EXPECT_FALSE(doc["px4_link_ok"].as<bool>());
    EXPECT_FALSE(doc["remote_id"]["odid_mav_fresh"].as<bool>());
    EXPECT_FALSE(doc["remote_id"]["status_ok"].as<bool>());
    EXPECT_FALSE(doc["remote_id"]["error"].as<std::string>().empty());
    EXPECT_TRUE(doc["px4_params"].IsNull());
    ASSERT_TRUE(doc["px4_params_reason"]);
    EXPECT_FALSE(doc["px4_params_reason"].as<std::string>().empty());
}

// Text field containing "information" / "maintenance" is applied;
// non-finite numeric field is rejected & logged (throttled at 10 s); px4_params drops non-finite values.
TEST(CapabilitiesTruthTest, CompanionTextWithInfAndNanAppliedAndNonFiniteNumberRejected) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_caps_parse");
    std::mutex mu;
    std::string latest_caps;
    auto sub = node->create_subscription<std_msgs::msg::String>(
        "/d_parse/capabilities", rclcpp::QoS(10).reliable().transient_local(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            latest_caps = msg->data;
        });
    auto comp_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_parse/px4_companion_status", rclcpp::QoS(1).reliable().transient_local());

    DroneController ctrl(node.get(), "d_parse", "/d_parse_px4/fmu/", 1);

    std_msgs::msg::String valid_msg;
    valid_msg.data = "{\"px4_link_ok\":true,\"onboard_logger_ok\":true,\"onboard_disk_free_mb\":512.0,"
                     "\"odid_mav_fresh\":true,\"odid_mav_status_ok\":false,"
                     "\"odid_mav_error\":\"missing operator information during maintenance\","
                     "\"px4_params\":{\"RTL_RETURN_ALT\":30.0,\"BAD_NAN\":.nan,\"BAD_INF\":Infinity}}";
    comp_pub->publish(valid_msg);

    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        if (latest_caps.empty()) return false;
        YAML::Node doc = YAML::Load(latest_caps);
        return doc["onboard_logger_ok"].as<bool>() == true;
    }));

    {
        std::lock_guard<std::mutex> lock(mu);
        YAML::Node doc = YAML::Load(latest_caps);
        EXPECT_TRUE(doc["onboard_logger_ok"].as<bool>());
        EXPECT_EQ(doc["remote_id"]["error"].as<std::string>(), "missing operator information during maintenance");
        EXPECT_NEAR(doc["onboard_disk_free_mb"].as<double>(), 512.0, 0.2);
        ASSERT_TRUE(doc["px4_params"].IsMap());
        EXPECT_DOUBLE_EQ(doc["px4_params"]["RTL_RETURN_ALT"].as<double>(), 30.0);
        EXPECT_FALSE(doc["px4_params"]["BAD_NAN"]);
        EXPECT_FALSE(doc["px4_params"]["BAD_INF"]);
    }

    // Send 3 rejected updates within < 1 s (spinning after each so all 3 are delivered):
    // state must not change, and warning log must be throttled to 1.
    LogCapture logs;
    for (const char* bad : {
             "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"onboard_disk_free_mb\":1e500}",
             "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"stamp\":.nan}",
             "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"com_arm_odid\":.inf}"}) {
        std_msgs::msg::String bad_msg;
        bad_msg.data = bad;
        comp_pub->publish(bad_msg);
        spin_nodes_until({node}, [&]() { return false; }, 80ms);
    }

    {
        std::lock_guard<std::mutex> lock(mu);
        YAML::Node doc = YAML::Load(latest_caps);
        EXPECT_TRUE(doc["onboard_logger_ok"].as<bool>());
    }
    int warn_count = 0;
    for (const auto& entry : logs.snapshot()) {
        if (entry.severity >= RCUTILS_LOG_SEVERITY_WARN &&
            entry.message.find("Rejected companion status update") != std::string::npos) {
            ++warn_count;
            EXPECT_NE(entry.message.find("onboard_disk_free_mb"), std::string::npos);
        }
    }
    EXPECT_EQ(warn_count, 1);
}

namespace {

drone_interfaces::msg::TrafficStatus make_warning_status(
    uint32_t icao = 0xa1b2c3u,
    float rel_alt_m = 30.0f,
    uint8_t datum = drone_interfaces::msg::TrafficConflict::DATUM_PRESSURE,
    float range_m = 800.0f,
    float range_rate_mps = -50.0f) {
    drone_interfaces::msg::TrafficStatus st{};
    st.surveillance_ok = true;
    st.px4_feed_ok = true;
    st.own_pressure_valid = true;
    st.own_alt_pressure_m = 42.0f;
    st.own_hae_valid = true;
    st.own_alt_hae_m = 42.0f;
    st.h_wc_m = 610.0f;
    st.v_wc_m = 76.0f;
    st.lookahead_s = 45.0f;
    drone_interfaces::msg::TrafficConflict c{};
    c.icao_address = icao;
    c.callsign = "N123AB";
    c.source = 3;
    c.tier = drone_interfaces::msg::TrafficConflict::TIER_WARNING;
    c.alt_datum = datum;
    c.range_m = range_m;
    c.bearing_deg = 0.0f;
    c.rel_alt_m = rel_alt_m;
    c.vertical_rate_mps = 0.0f;
    c.range_rate_mps = range_rate_mps;
    c.time_to_loss_of_wc_s = 4.0f;
    c.t_cpa_s = 16.0f;
    c.hmd_m = 0.0f;
    c.vmd_m = std::fabs(rel_alt_m);
    c.position_age_s = 0.2f;
    c.kinematics_assumed = false;
    st.conflicts.push_back(c);
    return st;
}

void publish_home_and_pose(
    const rclcpp::Publisher<px4_msgs::msg::HomePosition>::SharedPtr& home_pub,
    const rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr& lpos_pub,
    const rclcpp::Publisher<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr& gpos_pub,
    float home_alt_amsl = 12.0f,
    float height_above_home = 30.0f) {
    px4_msgs::msg::HomePosition hp{};
    hp.lat = 0.0;
    hp.lon = 0.0;
    hp.alt = home_alt_amsl;
    hp.x = 0.0f;
    hp.y = 0.0f;
    hp.z = 0.0f;
    hp.valid_hpos = true;
    hp.valid_alt = true;
    hp.valid_lpos = true;
    hp.update_count = 1;
    home_pub->publish(hp);

    px4_msgs::msg::VehicleLocalPosition lp{};
    lp.xy_valid = true;
    lp.z_valid = true;
    lp.v_xy_valid = true;
    lp.v_z_valid = true;
    lp.x = 0.0f;
    lp.y = 0.0f;
    lp.z = -height_above_home;
    lp.heading = 0.0f;
    lp.xy_global = true;
    lp.z_global = true;
    lp.ref_lat = 0.0;
    lp.ref_lon = 0.0;
    lp.ref_alt = home_alt_amsl;
    lpos_pub->publish(lp);

    px4_msgs::msg::VehicleGlobalPosition gp{};
    gp.lat_lon_valid = gp.alt_valid = true;   // PX4 v1.18 publishes invalid ones too
    gp.lat = 0.0;
    gp.lon = 0.0;
    gp.alt = home_alt_amsl + height_above_home;
    gp.alt_ellipsoid = home_alt_amsl + height_above_home;
    gp.eph = 0.8f;
    gp.epv = 1.2f;
    gp.lat_lon_reset_counter = 1;
    gp.alt_reset_counter = 1;
    gp.dead_reckoning = false;
    gpos_pub->publish(gp);
}

}  // namespace

// On the ground (disarmed or armed pre-takeoff): emits PHASE_ALERT_ONLY "on the ground" once, sends zero PX4 commands.
// PX4's commander re-publishes vehicle_status at least every 500 ms (Commander.cpp:1898-1911) and drone_core counts it
// stale after DroneState::PX4_DATA_STALE_NS (1.5 s): a test that flies longer than that keeps sending it, like PX4.
rclcpp::TimerBase::SharedPtr keep_publishing(const rclcpp::Node::SharedPtr& px4_node,
                                             const rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr& pub,
                                             const px4_msgs::msg::VehicleStatus& vs) {
    return px4_node->create_wall_timer(std::chrono::milliseconds(500), [pub, &vs]() { pub->publish(vs); });
}

TEST(TrafficExec, NoAbortWhenNotAirborne) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_ground_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_ground_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_gnd_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_gnd_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_gnd/traffic/status", rclcpp::QoS(1).reliable());
    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_gnd/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_gnd", "/d_gnd_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_gnd_px4/fmu/", /*in_air=*/false);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::DISARMED;
    }));

    const auto wmsg = make_warning_status(0xabc111u);
    traffic_pub->publish(wmsg);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));

    // Second 4 Hz tick of the same warning while still on the ground does not spam duplicate ALERT_ONLY.
    traffic_pub->publish(wmsg);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 120ms);

    std::lock_guard<std::mutex> lock(mu);
    EXPECT_TRUE(cmds.empty());
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].phase, TA::PHASE_ALERT_ONLY);
    EXPECT_EQ(events[0].action, TA::ACTION_NONE);
    EXPECT_EQ(events[0].reason, "on the ground");
}

// PX4 v1.18 rejects VEHICLE_CMD_DO_CHANGE_ALTITUDE (186) unless nav_state is already AUTO_LOITER or GUIDED_COURSE
// (Commander.cpp:909-922, navigator_main.cpp:439-445). From any other mode (e.g. PATROL, AUTO_RTL, AUTO_MISSION),
// DESCEND_HOLD must switch to Hold (AUTO_LOITER) first, wait until vehicle_status shows Hold, then send
// VEHICLE_CMD_DO_CHANGE_ALTITUDE with param1 = home_alt_amsl + floor_m (12 + 20 = 32 AMSL).
TEST(TrafficExec, DescendHoldSendsDoChangeAltitudeAmsl) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_descend_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_descend_px4");

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_dsc_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL;  // non-failsafe RTL is interrupted
    vs.takeoff_time = 1000;

    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_dsc_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request);
            res->reply.command = req->request.command;
            if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE) {
                // Mirror PX4 v1.18 Commander.cpp:909-922: accepted only in Hold / Course, else TEMPORARILY_REJECTED.
                res->reply.result = (vs.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER)
                    ? px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED
                    : px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;
            } else if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE &&
                       std::lround(req->request.param2) == 4 && std::lround(req->request.param3) == 3) {
                vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
                status_pub->publish(vs);
                res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            } else {
                res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            }
        });

    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_dsc_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_dsc_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_dsc_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_dsc/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_dsc/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_dsc/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_dsc", "/d_dsc_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_dsc_px4/fmu/", /*in_air=*/true);

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);
    status_pub->publish(vs);
    auto status_repeat = keep_publishing(px4_node, status_pub, vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::AUTO_RTL;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    traffic_pub->publish(make_warning_status(0xa1b2c3u, 40.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1 && events.back().result == TA::RESULT_ACCEPTED;
    }));

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(cmds.size(), 2u);
    EXPECT_EQ(cmds[0].command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
    EXPECT_FLOAT_EQ(cmds[0].param2, 4.0f);
    EXPECT_FLOAT_EQ(cmds[0].param3, 3.0f);
    EXPECT_EQ(cmds[1].command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE);
    EXPECT_FLOAT_EQ(cmds[1].param1, 32.0f);
    EXPECT_FLOAT_EQ(cmds[1].param2, 0.0f);
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].phase, TA::PHASE_START);
    EXPECT_EQ(events[0].action, TA::ACTION_DESCEND_HOLD);
    EXPECT_EQ(events[0].result, TA::RESULT_ACCEPTED);
    EXPECT_FLOAT_EQ(events[0].target_alt_amsl_m, 32.0f);
    EXPECT_EQ(events[0].prev_nav_state, "AUTO_RTL");
}

// Escalates DESCEND_HOLD -> HOLD -> LAND on PX4 rejection; terminal failure does not latch.
TEST(TrafficExec, EscalatesDescendToHoldToLand) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_esc_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_esc_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    uint8_t land_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_esc_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND) {
                res->reply.result = land_reply;
            } else {
                res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;
            }
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_esc_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_esc_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_esc_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_esc_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_esc/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_esc/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_esc/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_esc", "/d_esc_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_esc_px4/fmu/", /*in_air=*/true);

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::OFFBOARD;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    // 1. All 3 refused -> does NOT latch so next status retries.
    traffic_pub->publish(make_warning_status(0xabc123u, 15.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 3;
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 3u);
        EXPECT_EQ(cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
        EXPECT_EQ(cmds[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
        EXPECT_EQ(cmds[2], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        EXPECT_EQ(events[2].action, TA::ACTION_LAND);
        EXPECT_EQ(events[2].result, TA::RESULT_REJECTED);
        cmds.clear();
        events.clear();
        land_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
    }
    EXPECT_TRUE(ctrl.traffic_lockout_reason("goto_location").empty());

    // 2. Retry: DESCEND_HOLD rejected, HOLD rejected, LAND accepted -> PHASE_ESCALATED + RESULT_ACCEPTED, latched!
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);
    traffic_pub->publish(make_warning_status(0xabc123u, 15.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 3;
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(events.size(), 3u);
        EXPECT_EQ(events[0].phase, TA::PHASE_START);
        EXPECT_EQ(events[0].action, TA::ACTION_DESCEND_HOLD);
        EXPECT_EQ(events[0].result, TA::RESULT_REJECTED);
        EXPECT_EQ(events[1].phase, TA::PHASE_ESCALATED);
        EXPECT_EQ(events[1].action, TA::ACTION_HOLD);
        EXPECT_EQ(events[1].result, TA::RESULT_REJECTED);
        EXPECT_EQ(events[2].phase, TA::PHASE_ESCALATED);
        EXPECT_EQ(events[2].action, TA::ACTION_LAND);
        EXPECT_EQ(events[2].result, TA::RESULT_ACCEPTED);
    }
    EXPECT_FALSE(ctrl.traffic_lockout_reason("goto_location").empty());
}

// Timed-out DO_CHANGE_ALTITUDE (no ack within 1.5 s, even while already in AUTO_LOITER) escalates to HOLD.
TEST(TrafficExec, NoAckEscalates) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_tmo_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_tmo_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_tmo_px4/fmu/vehicle_command",
        [&](std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> srv,
            const std::shared_ptr<rmw_request_id_t> header,
            const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req) {
            {
                std::lock_guard<std::mutex> lock(mu);
                cmds.push_back(req->request.command);
            }
            if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE) {
                return;  // Drop reply -> DroneAgent 1.5 s timeout -> RESULT_NO_ACK
            }
            px4_msgs::srv::VehicleCommand::Response res;
            res.reply.command = req->request.command;
            res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            srv->send_response(*header, res);
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_tmo_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_tmo_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_tmo_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_tmo_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_tmo/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_tmo/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_tmo/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_tmo", "/d_tmo_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_tmo_px4/fmu/", /*in_air=*/true);

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    auto status_repeat = keep_publishing(px4_node, status_pub, vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::AUTO_LOITER;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    traffic_pub->publish(make_warning_status(0xfed999u, 5.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 2;
    }, 3200ms));

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(cmds.size(), 2u);
    EXPECT_EQ(cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE);
    EXPECT_EQ(cmds[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
    EXPECT_EQ(events[0].action, TA::ACTION_DESCEND_HOLD);
    EXPECT_EQ(events[0].result, TA::RESULT_NO_ACK);
    EXPECT_EQ(events[1].phase, TA::PHASE_ESCALATED);
    EXPECT_EQ(events[1].action, TA::ACTION_HOLD);
    EXPECT_EQ(events[1].result, TA::RESULT_ACCEPTED);
}

// Stale or missing TrafficStatus (> 1.5 s) while armed+airborne emits PHASE_ALERT_ONLY within 2 s,
// and in BVLOS mode triggers RTL once lost_grace_s elapses.
TEST(TrafficExec, StaleStatusIsSurveillanceLost) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_stale_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_stale_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_stl_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_stl_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto bvlos_pub = node->create_publisher<std_msgs::msg::Bool>(
        "/d_stl/bvlos_mode", rclcpp::QoS(1).reliable().transient_local());
    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_stl/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_stl", "/d_stl_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_stl_px4/fmu/", /*in_air=*/true);

    // Verify default parameters match spec: status_stale_s = 1.5, lost_grace_s = 10.0, clear_s = 20.0.
    EXPECT_DOUBLE_EQ(node->get_parameter("traffic.status_stale_s").as_double(), 1.5);
    EXPECT_DOUBLE_EQ(node->get_parameter("traffic.lost_grace_s").as_double(), 10.0);
    EXPECT_DOUBLE_EQ(node->get_parameter("traffic.clear_s").as_double(), 20.0);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    auto status_repeat = keep_publishing(px4_node, status_pub, vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }, 2100ms));

    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_TRUE(cmds.empty());  // Not in BVLOS mode yet: alert only
        ASSERT_EQ(events.size(), 1u);
        EXPECT_EQ(events[0].phase, TA::PHASE_ALERT_ONLY);
        EXPECT_EQ(events[0].action, TA::ACTION_NONE);
        EXPECT_NE(events[0].reason.find("traffic status "), std::string::npos);
        EXPECT_NE(events[0].reason.find(" s old"), std::string::npos);
    }

    // Enable BVLOS mode and shorten lost_grace_s for integration test -> commands RTL.
    node->set_parameter(rclcpp::Parameter("traffic.lost_grace_s", 0.3));
    std_msgs::msg::Bool bv;
    bv.data = true;
    bvlos_pub->publish(bv);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 2;
    }, 1500ms));
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 1u);
        EXPECT_EQ(cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        EXPECT_EQ(events.back().phase, TA::PHASE_START);
        EXPECT_EQ(events.back().action, TA::ACTION_RTL);
        EXPECT_EQ(events.back().result, TA::RESULT_ACCEPTED);
    }
}

// Command lockout refuses goto/orbit/mission START/offboard during an episode while allowing hold/land/override.
TEST(TrafficLockout, GotoRefusedDuringEpisodeAndOverrideClears) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_lock_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_lock_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_lck_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_lck_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_lck_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_lck_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_lck_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_lck/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_lck/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_lck/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_lck", "/d_lck_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_lck_px4/fmu/", /*in_air=*/true);

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    traffic_pub->publish(make_warning_status(0xa1b2c3u, 25.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));

    auto goto_cli = px4_node->create_client<drone_interfaces::srv::GotoLocation>("/d_lck/goto_location");
    auto mc_cli = px4_node->create_client<drone_interfaces::srv::MissionControl>("/d_lck/mission_control");
    auto offb_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_lck/set_offboard");
    auto hold_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_lck/hold");
    auto ovr_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_lck/traffic_override");
    ASSERT_TRUE(goto_cli->wait_for_service(1s));

    // Goto, mission START, and set_offboard are all refused with "traffic avoidance active (a1b2c3)"
    auto greq = std::make_shared<drone_interfaces::srv::GotoLocation::Request>();
    greq->frame = drone_interfaces::srv::GotoLocation::Request::FRAME_LOCAL;
    greq->north = 10.0f;
    greq->east = 5.0f;
    greq->altitude = 25.0f;
    auto gfut = goto_cli->async_send_request(greq);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return gfut.wait_for(0s) == std::future_status::ready;
    }));
    const auto gres = gfut.get();
    EXPECT_FALSE(gres->success);
    EXPECT_EQ(gres->message, "goto_location refused: traffic avoidance active (a1b2c3)");

    auto mreq = std::make_shared<drone_interfaces::srv::MissionControl::Request>();
    mreq->command = "START";
    auto mfut = mc_cli->async_send_request(mreq);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return mfut.wait_for(0s) == std::future_status::ready;
    }));
    const auto mres = mfut.get();
    EXPECT_FALSE(mres->success);
    EXPECT_EQ(mres->message, "START refused: traffic avoidance active (a1b2c3)");

    auto ofut = offb_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ofut.wait_for(0s) == std::future_status::ready;
    }));
    const auto ores = ofut.get();
    EXPECT_FALSE(ores->success);
    EXPECT_EQ(ores->message, "set_offboard refused: traffic avoidance active (a1b2c3)");

    // Hold is always allowed even during an episode
    auto hfut = hold_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return hfut.wait_for(0s) == std::future_status::ready;
    }));
    EXPECT_TRUE(hfut.get()->success);

    // traffic_override clears lockout and suppresses re-triggering on the same warning aircraft
    auto ovfut = ovr_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ovfut.wait_for(0s) == std::future_status::ready;
    }));
    EXPECT_TRUE(ovfut.get()->success);
    EXPECT_TRUE(ctrl.traffic_lockout_reason("goto_location").empty());

    {
        std::lock_guard<std::mutex> lock(mu);
        events.clear();
    }
    traffic_pub->publish(make_warning_status(0xa1b2c3u, 25.0f));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 150ms);
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_TRUE(events.empty());
    }
    EXPECT_TRUE(ctrl.traffic_lockout_reason("goto_location").empty());
}

// PX4 data stops mid-episode (uXRCE-DDS link down): the landed state is UNKNOWN, which is not "landed or disarmed".
// The episode and its lockout stay, a new warning is an alert naming the unknown state (not "on the ground"), no
// command is sent, and the episode ends only once PX4 data shows what happened (here: disarmed).
TEST(TrafficEpisode, Px4DataLossKeepsEpisodeUntilPx4SaysLandedOrDisarmed) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);
    LogCapture logs;

    auto node = std::make_shared<rclcpp::Node>("test_traffic_stale_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_stale_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_stl_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_stl_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_stl_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_stl_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_stl_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_stl/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_stl/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_stl/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_stl", "/d_stl_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_stl_px4/fmu/", /*in_air=*/true);

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    auto status_repeat = keep_publishing(px4_node, status_pub, vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    traffic_pub->publish(make_warning_status(0xa1b2c3u, 25.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));
    ASSERT_EQ(ctrl.traffic_lockout_reason("START"), "START refused: traffic avoidance active (a1b2c3)");
    size_t cmds_at_start = 0;
    {
        std::lock_guard<std::mutex> lock(mu);
        cmds_at_start = cmds.size();
        events.clear();
    }

    // PX4 data stops (vehicle_status and the land detector): stale after 1.5 s; wait well past it.
    status_repeat->cancel();
    land.stop();
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 2500ms);
    EXPECT_EQ(ctrl.traffic_lockout_reason("START"), "START refused: traffic avoidance active (a1b2c3)");

    // A new warning while PX4 state is unknown: an alert that says so, no manoeuvre, the episode stays.
    traffic_pub->publish(make_warning_status(0xd4e5f6u, 25.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return !events.empty();
    }, 1000ms));
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_EQ(events[0].phase, TA::PHASE_ALERT_ONLY);
        EXPECT_NE(events[0].reason.find("PX4 landed state unknown: vehicle_status stale"), std::string::npos)
            << events[0].reason;
        EXPECT_NE(events[0].reason.find("no manoeuvre sent"), std::string::npos) << events[0].reason;
        EXPECT_EQ(cmds.size(), cmds_at_start);
    }
    EXPECT_EQ(ctrl.traffic_lockout_reason("START"), "START refused: traffic avoidance active (a1b2c3)");
    bool kept_logged = false;
    for (const auto& e : logs.snapshot()) {
        EXPECT_EQ(e.message.find("Traffic episode ended"), std::string::npos) << e.message;
        if (e.message.find("Traffic episode kept: PX4 landed state unknown: vehicle_status stale") !=
            std::string::npos) {
            kept_logged = true;
        }
    }
    EXPECT_TRUE(kept_logged);

    // PX4 data returns and shows the drone disarmed: now the episode ends, saying so.
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(vs);
    auto status_repeat2 = keep_publishing(px4_node, status_pub, vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.traffic_lockout_reason("START").empty();
    }, 1500ms));
    bool ended_disarmed = false;
    for (const auto& e : logs.snapshot()) {
        if (e.message.find("Traffic episode ended (disarmed).") != std::string::npos) {
            ended_disarmed = true;
        }
    }
    EXPECT_TRUE(ended_disarmed);
}

// Episode recovers with PHASE_CLEARED + ACTION_RTL only after clear_s with healthy surveillance and opening/gone starter.
TEST(TrafficRecovery, ClearAfter20sThenRtl) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    using TC = drone_interfaces::msg::TrafficConflict;
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_rec_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_rec_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_rec_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_rec_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(
        "/d_rec_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/d_rec_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    auto gpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
        "/d_rec_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
    auto fence_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_rec/geofence_status", rclcpp::QoS(1).reliable().transient_local());
    auto traffic_pub = node->create_publisher<drone_interfaces::msg::TrafficStatus>(
        "/d_rec/traffic/status", rclcpp::QoS(1).reliable());

    std::vector<TA> events;
    auto avoid_sub = node->create_subscription<TA>(
        "/d_rec/traffic/avoidance", rclcpp::QoS(10).reliable(),
        [&](const TA::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(*msg);
        });

    DroneController ctrl(node.get(), "d_rec", "/d_rec_px4/fmu/", 1);
    LandDetectorStub land(px4_node, "/d_rec_px4/fmu/", /*in_air=*/true);

    EXPECT_DOUBLE_EQ(node->get_parameter("traffic.clear_s").as_double(), 20.0);
    node->set_parameter(rclcpp::Parameter("traffic.clear_s", 0.4));

    std_msgs::msg::String fmsg;
    fmsg.data = R"({"hash":"abc123","points":4,"min_cruise_altitude_m":20.0,"error":null})";
    fence_pub->publish(fmsg);
    publish_home_and_pose(home_pub, lpos_pub, gpos_pub, 12.0f, 30.0f);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    auto status_repeat = keep_publishing(px4_node, status_pub, vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED;
    }));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    // 1. Trigger episode on 0xa1b2c3
    traffic_pub->publish(make_warning_status(0xa1b2c3u, 20.0f));
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));

    // 2. Starter aircraft drops to CAUTION but is still closing (range_rate_mps = -20) -> must NOT clear!
    auto closing_caut = make_warning_status(0xa1b2c3u, 20.0f, TC::DATUM_PRESSURE, 1500.0f, -20.0f);
    closing_caut.conflicts[0].tier = TC::TIER_CAUTION;
    traffic_pub->publish(closing_caut);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 550ms);
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_EQ(events.size(), 1u);
    }

    // 3. Data loss (surveillance_ok=false) -> must NOT clear by data loss!
    drone_interfaces::msg::TrafficStatus lost_st{};
    lost_st.surveillance_ok = false;
    lost_st.surveillance_problem = "traffic feed 6.0 s old";
    traffic_pub->publish(lost_st);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 550ms);
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_EQ(events.size(), 1u);
    }

    // 4. Healthy surveillance with starter aircraft opening (range_rate_mps = +40) -> recovers with RTL after clear_s!
    auto opening_adv = make_warning_status(0xa1b2c3u, 20.0f, TC::DATUM_PRESSURE, 1800.0f, 40.0f);
    opening_adv.conflicts[0].tier = TC::TIER_ADVISORY;
    traffic_pub->publish(opening_adv);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 2;
    }, 1200ms));

    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 2u);
        EXPECT_EQ(cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE);
        EXPECT_EQ(cmds[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        EXPECT_EQ(events.back().phase, TA::PHASE_CLEARED);
        EXPECT_EQ(events.back().action, TA::ACTION_RTL);
        EXPECT_EQ(events.back().result, TA::RESULT_ACCEPTED);
    }
    EXPECT_TRUE(ctrl.traffic_lockout_reason("goto_location").empty());
}

// Stale GPS (> 3 s) clears accuracy/DOP to NaN and clears jamming/spoofing flags.
TEST(DroneStateStaleGpsTest, StaleGpsClearsAccuracyDopAndFlags) {
    auto node = std::make_shared<rclcpp::Node>("test_stale_gps_node");
    DroneState state(node.get(), "/test_stale_px4/fmu/", "d_gps");

    auto gps_pub = node->create_publisher<px4_msgs::msg::SensorGps>(
        "/test_stale_px4/fmu/out/vehicle_gps_position" + drone_core::px4_topic_suffix<px4_msgs::msg::SensorGps>(), rclcpp::QoS(1).best_effort());

    std::mutex mu;
    drone_interfaces::msg::DroneState latest_msg;
    auto state_sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/d_gps/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            latest_msg = *msg;
        });

    px4_msgs::msg::SensorGps gps{};
    gps.fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_3D;
    gps.satellites_used = 11;
    gps.eph = 0.9f;
    gps.epv = 1.5f;
    gps.hdop = 0.7f;
    gps.vdop = 1.2f;
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_MITIGATED;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_MITIGATED;
    gps_pub->publish(gps);

    DroneState::GpsData gd;
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { return state.get_gps_data(gd) && gd.fix_type == "3D"; }));
    EXPECT_TRUE(gd.jamming_detected);
    EXPECT_TRUE(gd.spoofing_detected);

    std::this_thread::sleep_for(3100ms);

    EXPECT_FALSE(state.get_gps_data(gd));
    EXPECT_EQ(gd.fix_type, "NONE");
    EXPECT_EQ(gd.satellites_used, 0u);
    EXPECT_TRUE(std::isnan(gd.hdop));
    EXPECT_TRUE(std::isnan(gd.vdop));
    EXPECT_TRUE(std::isnan(gd.accuracy_horizontal));
    EXPECT_TRUE(std::isnan(gd.accuracy_vertical));
    EXPECT_FALSE(gd.jamming_detected);
    EXPECT_FALSE(gd.spoofing_detected);
    EXPECT_FALSE(gd.valid);

    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return latest_msg.gps_fix_type == "NONE";
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_EQ(latest_msg.gps_satellites_used, 0u);
        EXPECT_TRUE(std::isnan(latest_msg.gps_hdop));
        EXPECT_TRUE(std::isnan(latest_msg.gps_vdop));
        EXPECT_TRUE(std::isnan(latest_msg.gps_accuracy_horizontal));
        EXPECT_TRUE(std::isnan(latest_msg.gps_accuracy_vertical));
        EXPECT_FALSE(latest_msg.gps_jamming_detected);
        EXPECT_FALSE(latest_msg.gps_spoofing_detected);
    }
}

TEST(CapabilitiesTruthTest, SerializeParamsMapQuotesNonJsonNumbersAndEscapesStrings) {
    YAML::Node m;
    m["HEX"] = "0x10";
    m["LEADING_DOT"] = ".5";
    m["LEADING_PLUS"] = "+5";
    m["TRAILING_DOT"] = "5.";
    m["LEADING_ZERO"] = "01.5";
    YAML::Node inf_str("inf");
    inf_str.SetTag("!");
    m["INF_STR"] = inf_str;
    m["INF_RAW"] = "inf";
    m["YES_WORD"] = "yes";
    m["QUOTED"] = "a \"quote\" and \\ slash";
    m["VALID_INT"] = "-12";
    m["VALID_FLOAT"] = "0.5";
    m["VALID_EXP"] = "1.5e-3";
    m["VALID_BOOL"] = "true";

    const std::string out = drone_core::safety::serialize_params_map(m);
    ASSERT_FALSE(out.empty());
    // Must not contain invalid unquoted JSON number tokens or unquoted words
    EXPECT_EQ(out.find(":0x10"), std::string::npos) << out;
    EXPECT_EQ(out.find(":.5"), std::string::npos) << out;
    EXPECT_EQ(out.find(":+5"), std::string::npos) << out;
    EXPECT_EQ(out.find(":5."), std::string::npos) << out;
    EXPECT_EQ(out.find(":01.5"), std::string::npos) << out;
    EXPECT_EQ(out.find(":inf"), std::string::npos) << out;
    EXPECT_EQ(out.find(":yes"), std::string::npos) << out;
    // Edge tokens must be quoted strings (and unquoted inf dropped)
    EXPECT_NE(out.find("\"HEX\":\"0x10\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"LEADING_DOT\":\".5\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"LEADING_PLUS\":\"+5\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"TRAILING_DOT\":\"5.\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"LEADING_ZERO\":\"01.5\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"INF_STR\":\"inf\""), std::string::npos) << out;
    EXPECT_EQ(out.find("INF_RAW"), std::string::npos) << out;
    EXPECT_NE(out.find("\"YES_WORD\":\"yes\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"QUOTED\":\"a \\\"quote\\\" and \\\\ slash\""), std::string::npos) << out;
    EXPECT_NE(out.find("\"VALID_INT\":-12"), std::string::npos) << out;
    EXPECT_NE(out.find("\"VALID_FLOAT\":0.5"), std::string::npos) << out;
    EXPECT_NE(out.find("\"VALID_EXP\":1.5e-3"), std::string::npos) << out;
    EXPECT_NE(out.find("\"VALID_BOOL\":true"), std::string::npos) << out;
}

// T1: Armed vehicle -> /kill sends 400 (param1=0, param2=21196), PX4 ACCEPTED + DISARMED -> "Motors stopped".
TEST(EmergencyStopTruthTest, ArmedKillAcceptedAndDisarmedStopsMotors) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t1_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_kill_t1_px4");

    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_kill_t1_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_kill_t1_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t1/kill");

    DroneController ctrl(node.get(), "d_kill_t1", "/d_kill_t1_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && kill_cli->service_is_ready();
    }, 800ms));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    auto fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return cmds.size() >= 1u;
    }));

    // Publish DISARMED after the command arrives at PX4.
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto resp = fut.get();
    EXPECT_TRUE(resp->success) << resp->message;
    EXPECT_EQ(resp->message.rfind("Motors stopped", 0), 0u) << resp->message;

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(cmds.size(), 1u);
    EXPECT_EQ(cmds[0].command, 400u);
    EXPECT_FLOAT_EQ(cmds[0].param1, 0.0f);
    EXPECT_FLOAT_EQ(cmds[0].param2, 21196.0f);
    EXPECT_TRUE(std::isnan(cmds[0].param3));
    EXPECT_TRUE(std::isnan(cmds[0].param4));
    EXPECT_TRUE(std::isnan(cmds[0].param5));
    EXPECT_TRUE(std::isnan(cmds[0].param6));
    EXPECT_TRUE(std::isnan(cmds[0].param7));
}

// T2: PX4 TEMPORARILY_REJECTED -> success=false, starts "Emergency stop NOT confirmed", contains "TEMPORARILY_REJECTED".
TEST(EmergencyStopTruthTest, KillTemporarilyRejectedReportsNotConfirmed) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t2_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_kill_t2_px4");

    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_kill_t2_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_kill_t2_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t2/kill");

    DroneController ctrl(node.get(), "d_kill_t2", "/d_kill_t2_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && kill_cli->service_is_ready();
    }, 800ms));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    auto fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto resp = fut.get();
    EXPECT_FALSE(resp->success) << resp->message;
    EXPECT_EQ(resp->message.rfind("Emergency stop NOT confirmed", 0), 0u) << resp->message;
    EXPECT_NE(resp->message.find("TEMPORARILY_REJECTED"), std::string::npos) << resp->message;
}

// T3: PX4 ACCEPTED but vehicle_status stays ARMED -> success=false after ~1.0 s (between 0.9 s and 2.0 s after ack).
TEST(EmergencyStopTruthTest, KillAcceptedButStaysArmedTimesOutAfterOneSecond) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t3_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_kill_t3_px4");

    std::mutex mu;
    std::chrono::steady_clock::time_point ack_time{};
    bool ack_sent = false;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_kill_t3_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            ack_time = std::chrono::steady_clock::now();
            ack_sent = true;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_kill_t3_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t3/kill");

    DroneController ctrl(node.get(), "d_kill_t3", "/d_kill_t3_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && kill_cli->service_is_ready();
    }, 800ms));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    std::chrono::steady_clock::time_point reply_time{};
    bool got_reply = false;
    std_srvs::srv::Trigger::Response resp_copy;
    kill_cli->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            const auto r = future.get();
            std::lock_guard<std::mutex> lock(mu);
            reply_time = std::chrono::steady_clock::now();
            resp_copy = *r;
            got_reply = true;
        });

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return got_reply;
    }, 3000ms));

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_TRUE(ack_sent);
    const double dt_s = std::chrono::duration<double>(reply_time - ack_time).count();
    EXPECT_FALSE(resp_copy.success) << resp_copy.message;
    EXPECT_EQ(resp_copy.message.rfind("Emergency stop NOT confirmed", 0), 0u) << resp_copy.message;
    EXPECT_NE(resp_copy.message.find("ARMED"), std::string::npos) << resp_copy.message;
    EXPECT_NE(resp_copy.message.find("after 1.0 s"), std::string::npos) << resp_copy.message;
    EXPECT_GE(dt_s, 0.9);
    EXPECT_LE(dt_s, 2.0);
}

// T4: No PX4 vehicle_command service -> success=false, starts "Emergency stop NOT sent", 0 commands.
TEST(EmergencyStopTruthTest, KillWithoutPx4ServiceReportsNotSent) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t4_node");
    auto caller_node = std::make_shared<rclcpp::Node>("test_kill_t4_caller");
    auto kill_cli = caller_node->create_client<std_srvs::srv::Trigger>("/d_kill_t4/kill");

    DroneController ctrl(node.get(), "d_kill_t4", "/d_kill_t4_px4/fmu/", 1);

    ASSERT_TRUE(spin_nodes_until({node, caller_node}, [&]() {
        return kill_cli->service_is_ready();
    }, 800ms));

    auto fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, caller_node}, [&]() {
        return fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto resp = fut.get();
    EXPECT_FALSE(resp->success) << resp->message;
    EXPECT_EQ(resp->message.rfind("Emergency stop NOT sent", 0), 0u) << resp->message;
}

// T5: Already DISARMED before /kill, PX4 ACCEPTED -> success=true, starts "Already disarmed".
TEST(EmergencyStopTruthTest, KillWhenAlreadyDisarmedReportsAlreadyDisarmed) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t5_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_kill_t5_px4");

    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_kill_t5_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_kill_t5_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t5/kill");

    DroneController ctrl(node.get(), "d_kill_t5", "/d_kill_t5_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::DISARMED && kill_cli->service_is_ready();
    }, 800ms));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    auto fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto resp = fut.get();
    EXPECT_TRUE(resp->success) << resp->message;
    EXPECT_EQ(resp->message.rfind("Already disarmed", 0), 0u) << resp->message;

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(cmds.size(), 1u);
    EXPECT_EQ(cmds[0].command, 400u);
    EXPECT_FLOAT_EQ(cmds[0].param1, 0.0f);
    EXPECT_FLOAT_EQ(cmds[0].param2, 21196.0f);
}

// T6: First command in flight (deferred reply), /arm queued behind it, then /kill called ->
// /arm is cancelled and never sent to PX4, /kill goes out right after the first command, normal sends work after.
TEST(EmergencyStopTruthTest, KillJumpsQueueAndCancelsQueuedCommands) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_kill_t6_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_kill_t6_px4");

    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> deferred_srv;
    std::shared_ptr<rmw_request_id_t> deferred_hdr;
    uint32_t deferred_cmd = 0;
    bool hold_first = true;

    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_kill_t6_px4/fmu/vehicle_command",
        [&](std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> srv,
            const std::shared_ptr<rmw_request_id_t> header,
            const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req) {
            {
                std::lock_guard<std::mutex> lock(mu);
                cmds.push_back(req->request);
                if (hold_first) {
                    hold_first = false;
                    deferred_srv = srv;
                    deferred_hdr = header;
                    deferred_cmd = req->request.command;
                    return;
                }
            }
            px4_msgs::srv::VehicleCommand::Response res;
            res.reply.command = req->request.command;
            res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            srv->send_response(*header, res);
        });
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_kill_t6_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
    auto land_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t6/land");
    auto arm_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t6/arm");
    auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t6/kill");
    auto disarm_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_t6/disarm");

    DroneController ctrl(node.get(), "d_kill_t6", "/d_kill_t6_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED &&
               land_cli->service_is_ready() && arm_cli->service_is_ready() &&
               kill_cli->service_is_ready() && disarm_cli->service_is_ready();
    }, 800ms));
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

    LogCapture logs;

    // 1. Send /land -> in flight at fake PX4 (reply deferred).
    auto land_fut = land_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return cmds.size() == 1u;
    }));

    // 2. Send /arm -> queued behind /land in DroneAgent.
    auto arm_fut = arm_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    spin_nodes_until({node, px4_node}, [&]() {
        for (const auto& e : logs.snapshot()) {
            if (e.message.find("queued behind pending command") != std::string::npos ||
                e.message.find("Command 400") != std::string::npos) {
                return true;
            }
        }
        return false;
    }, 150ms);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 50ms);

    // 3. Send /kill -> cancels queued /arm and places force-disarm at queue head.
    auto kill_fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return arm_fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto arm_resp = arm_fut.get();
    EXPECT_FALSE(arm_resp->success) << arm_resp->message;
    EXPECT_NE(arm_resp->message.find("cancelled"), std::string::npos) << arm_resp->message;

    // 4. Release the deferred first reply -> /kill goes next, /arm never arrives.
    {
        std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> srv;
        std::shared_ptr<rmw_request_id_t> hdr;
        uint32_t c = 0;
        {
            std::lock_guard<std::mutex> lock(mu);
            srv = deferred_srv;
            hdr = deferred_hdr;
            c = deferred_cmd;
        }
        ASSERT_NE(srv, nullptr);
        px4_msgs::srv::VehicleCommand::Response res;
        res.reply.command = c;
        res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        srv->send_response(*hdr, res);
    }

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return cmds.size() >= 2u;
    }));

    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(vs);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return land_fut.wait_for(0s) == std::future_status::ready &&
               kill_fut.wait_for(0s) == std::future_status::ready;
    }));

    const auto land_resp = land_fut.get();
    const auto kill_resp = kill_fut.get();
    EXPECT_TRUE(land_resp->success) << land_resp->message;
    EXPECT_TRUE(kill_resp->success) << kill_resp->message;
    EXPECT_EQ(kill_resp->message.rfind("Motors stopped", 0), 0u) << kill_resp->message;

    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 2u);
        EXPECT_EQ(cmds[0].command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        EXPECT_EQ(cmds[1].command, 400u);
        EXPECT_FLOAT_EQ(cmds[1].param1, 0.0f);
        EXPECT_FLOAT_EQ(cmds[1].param2, 21196.0f);
    }

    int cancel_warns = 0;
    for (const auto& e : logs.snapshot()) {
        if (e.severity >= RCUTILS_LOG_SEVERITY_WARN && e.message.find("cancelled") != std::string::npos) {
            ++cancel_warns;
        }
    }
    EXPECT_EQ(cancel_warns, 1);

    // 5. Normal sends after /kill behave as before.
    auto disarm_fut = disarm_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return disarm_fut.wait_for(0s) == std::future_status::ready;
    }));
    const auto disarm_resp = disarm_fut.get();
    EXPECT_TRUE(disarm_resp->success) << disarm_resp->message;
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 3u);
        EXPECT_EQ(cmds[2].command, 400u);
        EXPECT_FLOAT_EQ(cmds[2].param1, 0.0f);
        EXPECT_FLOAT_EQ(cmds[2].param2, 0.0f);
    }
}

// Direct DroneAgent + /kill edge cases: sendVehicleCommand / sendVehicleCommandFull get result 6 (CANCELLED),
// cancel callbacks run outside mutex_ (re-entrant enqueue succeeds behind emergency cmd), and /kill confirms
// "no ack; effect confirmed from vehicle_status" when PX4 drops the ack but disarms.
TEST(EmergencyStopTruthTest, PlainCallbacksGetCancelledAndNoAckDisarmEffectConfirmed) {
    // Part A: DroneAgent cancel callbacks for sendVehicleCommand / sendVehicleCommandFull + re-entrancy.
    {
        auto agent_node = std::make_shared<rclcpp::Node>("test_agent_emerg_node");
        auto px4_node = std::make_shared<rclcpp::Node>("test_agent_emerg_px4");

        std::mutex mu;
        std::vector<uint32_t> rx_cmds;
        std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> deferred_srv;
        std::shared_ptr<rmw_request_id_t> deferred_hdr;
        uint32_t deferred_cmd = 0;
        bool hold_first = true;

        auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
            "/d_ag_px4/fmu/vehicle_command",
            [&](std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> srv,
                const std::shared_ptr<rmw_request_id_t> header,
                const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req) {
                {
                    std::lock_guard<std::mutex> lock(mu);
                    rx_cmds.push_back(req->request.command);
                    if (hold_first) {
                        hold_first = false;
                        deferred_srv = srv;
                        deferred_hdr = header;
                        deferred_cmd = req->request.command;
                        return;
                    }
                }
                px4_msgs::srv::VehicleCommand::Response res;
                res.reply.command = req->request.command;
                res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
                srv->send_response(*header, res);
            });

        DroneAgent agent(agent_node.get(), "/d_ag_px4/fmu/", "d_ag", 1);
        ASSERT_TRUE(spin_nodes_until({agent_node, px4_node}, [&]() { return agent.is_service_ready(); }, 800ms));

        uint8_t in_flight_res = 255;
        agent.sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0f, 0.0f,
                                 [&](uint8_t r) {
                                     std::lock_guard<std::mutex> lock(mu);
                                     in_flight_res = r;
                                 });
        ASSERT_TRUE(spin_nodes_until({agent_node, px4_node}, [&]() {
            std::lock_guard<std::mutex> lock(mu);
            return rx_cmds.size() == 1u;
        }));

        uint8_t plain_res = 255;
        uint8_t full_res = 255;
        uint8_t after_res = 255;
        DroneAgent::Ack cmd_ack{};
        bool got_cmd_ack = false;

        // Queued plain command whose cancel callback re-entrantly enqueues a normal follow-up command.
        agent.sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 3.0f,
                                 [&](uint8_t r) {
                                     plain_res = r;
                                     agent.sendVehicleCommand(
                                         px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH, 0.0f, 0.0f,
                                         [&](uint8_t r2) {
                                             std::lock_guard<std::mutex> lock(mu);
                                             after_res = r2;
                                         });
                                 });
        agent.sendVehicleCommandFull(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT, 10.0f, 2.0f, 0.0f, NAN,
                                     0.0, 0.0, 10.0f, [&](uint8_t r) { full_res = r; });
        agent.sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f, NAN, NAN,
                          NAN, NAN, NAN, [&](const DroneAgent::Ack& a) {
                              cmd_ack = a;
                              got_cmd_ack = true;
                          });

        DroneAgent::Ack emerg_ack{};
        bool got_emerg = false;
        agent.sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, 21196.0f, NAN, NAN,
                          NAN, NAN, NAN,
                          [&](const DroneAgent::Ack& a) {
                              std::lock_guard<std::mutex> lock(mu);
                              emerg_ack = a;
                              got_emerg = true;
                          },
                          /*emergency=*/true);

        EXPECT_EQ(plain_res, 6u);
        EXPECT_EQ(full_res, 6u);
        ASSERT_TRUE(got_cmd_ack);
        EXPECT_FALSE(cmd_ack.replied);
        EXPECT_FALSE(cmd_ack.accepted());
        EXPECT_EQ(DroneAgent::describe(cmd_ack), "ARM_DISARM cancelled: emergency stop sent first (never sent to PX4)");

        {
            px4_msgs::srv::VehicleCommand::Response res;
            res.reply.command = deferred_cmd;
            res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            deferred_srv->send_response(*deferred_hdr, res);
        }

        ASSERT_TRUE(spin_nodes_until({agent_node, px4_node}, [&]() {
            std::lock_guard<std::mutex> lock(mu);
            return got_emerg && after_res == 0u;
        }));

        std::lock_guard<std::mutex> lock(mu);
        EXPECT_EQ(in_flight_res, 0u);
        EXPECT_TRUE(emerg_ack.accepted());
        ASSERT_EQ(rx_cmds.size(), 3u);
        EXPECT_EQ(rx_cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        EXPECT_EQ(rx_cmds[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM);
        EXPECT_EQ(rx_cmds[2], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
    }

    // Part B: /kill when PX4 drops the ack but vehicle_status becomes DISARMED -> effect_seen confirms disarm.
    {
        ScopedTempDir tmp;
        ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

        auto node = std::make_shared<rclcpp::Node>("test_kill_noack_node");
        auto px4_node = std::make_shared<rclcpp::Node>("test_kill_noack_px4");

        std::mutex mu;
        bool got_req = false;
        auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
            "/d_kill_noack_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
        auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
            "/d_kill_noack_px4/fmu/vehicle_command",
            [&](std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> /*srv*/,
                const std::shared_ptr<rmw_request_id_t> /*header*/,
                const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> /*req*/) {
                px4_msgs::msg::VehicleStatus disarmed{};
                disarmed.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
                disarmed.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
                status_pub->publish(disarmed);
                std::lock_guard<std::mutex> lock(mu);
                got_req = true;
                // Intentionally drop reply to trigger DroneAgent's 1.5 s timeout + effect_checker.
            });
        auto kill_cli = px4_node->create_client<std_srvs::srv::Trigger>("/d_kill_noack/kill");

        DroneController ctrl(node.get(), "d_kill_noack", "/d_kill_noack_px4/fmu/", 1);

        px4_msgs::msg::VehicleStatus vs{};
        vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        status_pub->publish(vs);

        ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
            return ctrl.get_arming_state() == ArmingState::ARMED && kill_cli->service_is_ready();
        }, 800ms));
        spin_nodes_until({node, px4_node}, [&]() { return false; }, 100ms);

        auto fut = kill_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
            return fut.wait_for(0s) == std::future_status::ready;
        }, 3000ms));

        const auto resp = fut.get();
        EXPECT_TRUE(got_req);
        EXPECT_TRUE(resp->success) << resp->message;
        EXPECT_EQ(resp->message,
                  "Motors stopped: PX4 disarmed d_kill_noack (no ack; effect confirmed from vehicle_status)");
    }
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}

TEST(DaaGateTest, DroppedDaaCheckIsASurveillanceProblem) {
    using drone_core::safety::daa_gate_problem;
    EXPECT_EQ(daa_gate_problem(true, true, ""), "");
    EXPECT_EQ(daa_gate_problem(true, false, "PX4 dropped the DAA arming check (no reply to 4 requests)"),
              "PX4 dropped the DAA arming check (no reply to 4 requests)");
    EXPECT_EQ(daa_gate_problem(true, false, ""), "onboard DAA arming check not in force");
    EXPECT_EQ(daa_gate_problem(false, false, "old"), "");   // no fresh drone_patrol heartbeat: not this rule

    // In BVLOS mode it is handled like any surveillance loss: alert, then Return after the grace.
    drone_core::safety::TrafficDecisionInput in;
    in.armed = true;
    in.airborne = true;
    in.raw_nav_state = 4;   // AUTO_LOITER
    in.surveillance_lost = true;
    in.surveillance_problem = daa_gate_problem(true, false, "PX4 dropped the DAA arming check");
    in.bvlos_mode = true;
    in.surveillance_lost_s = 1.0;
    auto dec = drone_core::safety::choose_traffic_action(in);
    EXPECT_EQ(dec.phase, drone_interfaces::msg::TrafficAvoidance::PHASE_ALERT_ONLY);
    EXPECT_EQ(dec.reason, "surveillance lost: PX4 dropped the DAA arming check");
    in.surveillance_lost_s = 11.0;
    dec = drone_core::safety::choose_traffic_action(in);
    EXPECT_EQ(dec.action, drone_interfaces::msg::TrafficAvoidance::ACTION_RTL);
}

TEST(DaaGateTest, DronePatrolGoneQuietTakesTheDaaCheckWithIt) {
    using drone_core::safety::daa_gate_problem;
    // The last heartbeat said "registered", but drone_patrol died: after 2 s that is the surveillance problem.
    EXPECT_EQ(daa_gate_problem(false, true, "", 1.9), "");
    EXPECT_EQ(daa_gate_problem(false, true, "", 2.0), "");
    EXPECT_EQ(daa_gate_problem(false, true, "", 2.1),
              "drone_patrol not reporting for 2.1 s: onboard DAA arming check gone");
    EXPECT_EQ(daa_gate_problem(true, true, "", 0.2), "");

    drone_core::safety::TrafficDecisionInput in;
    in.armed = true;
    in.airborne = true;
    in.raw_nav_state = 4;   // AUTO_LOITER
    in.surveillance_lost = true;
    in.surveillance_problem = daa_gate_problem(false, true, "", 2.1);
    in.bvlos_mode = true;
    in.lost_grace_s = 10.0;
    in.surveillance_lost_s = 0.1;
    auto dec = drone_core::safety::choose_traffic_action(in);
    EXPECT_EQ(dec.phase, drone_interfaces::msg::TrafficAvoidance::PHASE_ALERT_ONLY);
    EXPECT_EQ(dec.reason, "surveillance lost: drone_patrol not reporting for 2.1 s: onboard DAA arming check gone");
    in.surveillance_lost_s = 9.9;
    EXPECT_EQ(drone_core::safety::choose_traffic_action(in).phase,
              drone_interfaces::msg::TrafficAvoidance::PHASE_ALERT_ONLY);
    in.surveillance_lost_s = 10.0;
    EXPECT_EQ(drone_core::safety::choose_traffic_action(in).action,
              drone_interfaces::msg::TrafficAvoidance::ACTION_RTL);
}

TEST(OnboardNodeWatchTest, StaleNodesAreLostOnlyWhileArmed) {
    using drone_core::safety::onboard_nodes_lost;
    EXPECT_TRUE(onboard_nodes_lost(true, 0.2, 0.5).empty());
    EXPECT_TRUE(onboard_nodes_lost(true, 2.0, 2.0).empty());          // at the limit: still reporting
    EXPECT_TRUE(onboard_nodes_lost(false, 60.0, 60.0).empty());       // on the ground: the pre-flight check's business

    auto lost = onboard_nodes_lost(true, 2.05, 0.4);
    ASSERT_EQ(lost.size(), 1u);
    EXPECT_EQ(lost[0].first, "drone_patrol");
    EXPECT_EQ(lost[0].second, "drone_patrol not reporting for 2.0 s: onboard DAA arming check and PATROL gone");

    lost = onboard_nodes_lost(true, 0.1, 3.0);
    ASSERT_EQ(lost.size(), 1u);
    EXPECT_EQ(lost[0].first, "drone_landing");
    EXPECT_EQ(lost[0].second,
              "drone_landing not reporting for 3.0 s: landing-spot check (LZ_CHECK) gone, RTL lands unchecked");

    EXPECT_EQ(onboard_nodes_lost(true, 5.0, 5.0).size(), 2u);
}
