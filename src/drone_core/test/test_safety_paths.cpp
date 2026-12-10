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
#include <drone_interfaces/msg/drone_state.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <std_msgs/msg/string.hpp>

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

// Verify traffic_abort_mode for every non-abort nav state plus OFFBOARD/AUTO_LOITER/AUTO_MISSION/external.
TEST(TrafficAbortModeTest, CoversAllListedAndAutonomousNavStates) {
    using VS = px4_msgs::msg::VehicleStatus;

    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_RTL));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_LAND));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_PRECLAND));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_DESCEND));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_TERMINATION));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_MANUAL));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_ALTCTL));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_POSCTL));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_POSITION_SLOW));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_ACRO));
    EXPECT_FALSE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_STAB));

    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_OFFBOARD));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_LOITER));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_MISSION));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_TAKEOFF));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_ORBIT));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_FOLLOW_TARGET));
    EXPECT_TRUE(DroneController::traffic_abort_mode(VS::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF));
    for (uint8_t ext = 23; ext <= 30; ++ext) {
        EXPECT_TRUE(DroneController::traffic_abort_mode(ext)) << "external nav_state " << static_cast<int>(ext);
    }
}

// No companion data -> onboard_logger_ok=false with reason, regardless of free disk.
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
        "{\"px4_firmware_version\":\"1.15.4\",\"px4_git_sha\":\"abcdef1234\",\"px4_link_ok\":true,"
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
    EXPECT_EQ(fresh_v.px4_firmware_version, "1.15.4");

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

    // Fresh status reporting onboard_logger_ok=false (e.g. SDLOG_MODE=-1) reports false with reason.
    CompanionData disabled_cs;
    ASSERT_EQ(parse_companion_json(
                  "{\"px4_link_ok\":true,\"onboard_logger_ok\":false,\"px4_sdlog_mode\":-1}",
                  CompanionData{}, false, 1000.0, t0, disabled_cs, err),
              CompanionParseStatus::ACCEPTED);
    const auto dis_v = evaluate_companion(disabled_cs, t0 + std::chrono::seconds(1));
    EXPECT_FALSE(dis_v.onboard_logger_ok);
    EXPECT_NE(dis_v.onboard_logger_reason.find("SDLOG_MODE"), std::string::npos);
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
          << "{\"px4_firmware_version\":\"1.15.4\",\"px4_link_ok\":true,\"onboard_logger_ok\":true,"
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
          << "{\"px4_firmware_version\":\"1.15.4\",\"px4_link_ok\":true,\"onboard_logger_ok\":true,"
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

// No traffic abort when not airborne (disarmed landed, or armed on ground before takeoff).
TEST(TrafficAvoidanceTruthTest, NoAbortWhenNotAirborne) {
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
        "/d_gnd_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
    auto conflict_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_gnd/traffic_conflict", rclcpp::QoS(10).reliable());
    std::vector<std::string> events;
    auto avoid_sub = node->create_subscription<std_msgs::msg::String>(
        "/d_gnd/traffic_avoidance", rclcpp::QoS(10).reliable(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(msg->data);
        });

    DroneController ctrl(node.get(), "d_gnd", "/d_gnd_px4/fmu/", 1);

    // 1. Disarmed in OFFBOARD.
    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    vs.takeoff_time = 0;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::DISARMED && ctrl.get_nav_state() == NavState::OFFBOARD;
    }));

    std_msgs::msg::String cmsg;
    cmsg.data = "{\"icao\":\"abc111\",\"callsign\":\"N111\",\"range_m\":250.0,\"rel_alt_m\":0.0}";
    conflict_pub->publish(cmsg);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 150ms);

    // 2. Armed ON_GROUND (takeoff_time == 0) in AUTO_TAKEOFF.
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
    vs.takeoff_time = 0;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::AUTO_TAKEOFF;
    }));
    conflict_pub->publish(cmsg);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 150ms);

    std::lock_guard<std::mutex> lock(mu);
    EXPECT_TRUE(cmds.empty());
    EXPECT_TRUE(events.empty());
}

// Accepted RTL -> AUTO_RTL/accepted + latched; agent-not-ready fails without latching and retries.
TEST(TrafficAvoidanceTruthTest, RtlAcceptedLatchesAndAgentNotReadyRetries) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_rtl_ok_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_rtl_ok_px4");

    std::mutex mu;
    std::vector<std::string> events;
    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_rtl_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
    auto conflict_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_rtl/traffic_conflict", rclcpp::QoS(10).reliable());
    auto avoid_sub = node->create_subscription<std_msgs::msg::String>(
        "/d_rtl/traffic_avoidance", rclcpp::QoS(10).reliable(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(msg->data);
        });

    DroneController ctrl(node.get(), "d_rtl", "/d_rtl_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::AUTO_LOITER;
    }));

    // 1. No vehicle_command service exists yet -> NONE/failed, not latched.
    std_msgs::msg::String cmsg;
    cmsg.data = "{\"icao\":\"def456\",\"callsign\":null,\"range_m\":410.5,\"rel_alt_m\":12.0}";
    conflict_pub->publish(cmsg);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        YAML::Node ev = YAML::Load(events[0]);
        EXPECT_EQ(ev["action"].as<std::string>(), "NONE");
        EXPECT_EQ(ev["result"].as<std::string>(), "failed");
        EXPECT_TRUE(ev["callsign"].IsNull());
        EXPECT_NEAR(ev["range_m"].as<double>(), 410.5, 0.1);
        EXPECT_NEAR(ev["rel_alt_m"].as<double>(), 12.0, 0.1);
        EXPECT_EQ(ev["prev_mode"].as<std::string>(), "AUTO_LOITER");
        events.clear();
    }

    // 2. Bring up vehicle_command service accepting RTL -> retry succeeds with AUTO_RTL/accepted and latches.
    std::vector<uint32_t> cmds;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_rtl_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 150ms);

    conflict_pub->publish(cmsg);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds.size(), 1u);
        EXPECT_EQ(cmds[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        YAML::Node ev = YAML::Load(events[0]);
        EXPECT_EQ(ev["action"].as<std::string>(), "AUTO_RTL");
        EXPECT_EQ(ev["result"].as<std::string>(), "accepted");
        cmds.clear();
        events.clear();
    }

    // 3. Latch blocks second conflict while still in AUTO_LOITER.
    conflict_pub->publish(cmsg);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 150ms);
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_TRUE(cmds.empty());
        EXPECT_TRUE(events.empty());
    }
}

// Rejected RTL -> NAV_LAND accepted + latched; LAND failing -> NONE/failed, not latched.
TEST(TrafficAvoidanceTruthTest, RtlRejectedEscalatesToLandAndFailureDoesNotLatch) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds_received;
    uint8_t rtl_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;
    uint8_t land_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;

    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_trf_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            cmds_received.push_back(req->request.command);
            res->reply.command = req->request.command;
            if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH) {
                res->reply.result = rtl_reply;
            } else if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND) {
                res->reply.result = land_reply;
            } else {
                res->reply.result = 0;
            }
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_trf_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
    auto conflict_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_trf/traffic_conflict", rclcpp::QoS(10).reliable());
    std::vector<std::string> events;
    auto avoid_sub = node->create_subscription<std_msgs::msg::String>(
        "/d_trf/traffic_avoidance", rclcpp::QoS(10).reliable(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(msg->data);
        });

    DroneController ctrl(node.get(), "d_trf", "/d_trf_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::OFFBOARD;
    }));

    // 1. Both RTL and LAND are denied -> action "NONE", result "failed", error logged, NOT latched.
    LogCapture logs;
    std_msgs::msg::String cmsg;
    cmsg.data = "{\"icao\":\"abc123\",\"callsign\":\"N123\",\"range_m\":380.0,\"rel_alt_m\":-15.0}";
    conflict_pub->publish(cmsg);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));

    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds_received.size(), 2u);
        EXPECT_EQ(cmds_received[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        EXPECT_EQ(cmds_received[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        YAML::Node ev = YAML::Load(events[0]);
        EXPECT_EQ(ev["action"].as<std::string>(), "NONE");
        EXPECT_EQ(ev["result"].as<std::string>(), "failed");
        EXPECT_FALSE(ev["reason"].as<std::string>().empty());
        EXPECT_EQ(ev["icao"].as<std::string>(), "abc123");
        EXPECT_EQ(ev["callsign"].as<std::string>(), "N123");
        EXPECT_EQ(ev["prev_mode"].as<std::string>(), "OFFBOARD");
    }
    bool saw_err = false;
    for (const auto& e : logs.snapshot()) {
        if (e.severity >= RCUTILS_LOG_SEVERITY_ERROR) {
            saw_err = true;
        }
    }
    EXPECT_TRUE(saw_err);

    // 2. Next conflict retries (not latched): RTL still rejected, LAND now accepted -> action "LAND", result "accepted", latched!
    {
        std::lock_guard<std::mutex> lock(mu);
        cmds_received.clear();
        events.clear();
        rtl_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;
        land_reply = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
    }
    conflict_pub->publish(cmsg);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }));
    {
        std::lock_guard<std::mutex> lock(mu);
        ASSERT_EQ(cmds_received.size(), 2u);
        EXPECT_EQ(cmds_received[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        EXPECT_EQ(cmds_received[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        YAML::Node ev = YAML::Load(events[0]);
        EXPECT_EQ(ev["action"].as<std::string>(), "LAND");
        EXPECT_EQ(ev["result"].as<std::string>(), "accepted");
    }

    // 3. Third conflict while still in OFFBOARD is blocked by the latch.
    {
        std::lock_guard<std::mutex> lock(mu);
        cmds_received.clear();
        events.clear();
    }
    conflict_pub->publish(cmsg);
    spin_nodes_until({node, px4_node}, [&]() { return false; }, 200ms);
    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_TRUE(cmds_received.empty());
        EXPECT_TRUE(events.empty());
    }
}

// Timed-out RTL (no ack within agent timeout) escalates to NAV_LAND.
TEST(TrafficAvoidanceTruthTest, RtlTimeoutEscalatesToLand) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto node = std::make_shared<rclcpp::Node>("test_traffic_timeout_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_traffic_timeout_px4");

    std::mutex mu;
    std::vector<uint32_t> cmds_received;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_tmo_px4/fmu/vehicle_command",
        [&](std::shared_ptr<rclcpp::Service<px4_msgs::srv::VehicleCommand>> srv,
            const std::shared_ptr<rmw_request_id_t> header,
            const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req) {
            {
                std::lock_guard<std::mutex> lock(mu);
                cmds_received.push_back(req->request.command);
            }
            if (req->request.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH) {
                return;  // Drop reply to trigger DroneAgent's 1.5 s timeout.
            }
            px4_msgs::srv::VehicleCommand::Response res;
            res.reply.command = req->request.command;
            res.reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            srv->send_response(*header, res);
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_tmo_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
    auto conflict_pub = node->create_publisher<std_msgs::msg::String>(
        "/d_tmo/traffic_conflict", rclcpp::QoS(10).reliable());
    std::vector<std::string> events;
    auto avoid_sub = node->create_subscription<std_msgs::msg::String>(
        "/d_tmo/traffic_avoidance", rclcpp::QoS(10).reliable(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mu);
            events.push_back(msg->data);
        });

    DroneController ctrl(node.get(), "d_tmo", "/d_tmo_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION;
    vs.takeoff_time = 1000;
    status_pub->publish(vs);
    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        return ctrl.get_arming_state() == ArmingState::ARMED && ctrl.get_nav_state() == NavState::AUTO_MISSION;
    }));

    std_msgs::msg::String cmsg;
    cmsg.data = "{\"icao\":\"fed999\",\"callsign\":\"UAL9\",\"range_m\":300.0,\"rel_alt_m\":5.0}";
    conflict_pub->publish(cmsg);

    ASSERT_TRUE(spin_nodes_until({node, px4_node}, [&]() {
        std::lock_guard<std::mutex> lock(mu);
        return events.size() >= 1;
    }, 3000ms));

    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(cmds_received.size(), 2u);
    EXPECT_EQ(cmds_received[0], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
    EXPECT_EQ(cmds_received[1], px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
    YAML::Node ev = YAML::Load(events[0]);
    EXPECT_EQ(ev["action"].as<std::string>(), "LAND");
    EXPECT_EQ(ev["result"].as<std::string>(), "accepted");
    EXPECT_EQ(ev["prev_mode"].as<std::string>(), "AUTO_MISSION");
}

// Stale GPS (> 3 s) clears accuracy/DOP to NaN and clears jamming/spoofing flags.
TEST(DroneStateStaleGpsTest, StaleGpsClearsAccuracyDopAndFlags) {
    auto node = std::make_shared<rclcpp::Node>("test_stale_gps_node");
    DroneState state(node.get(), "/test_stale_px4/fmu/", "d_gps");

    auto gps_pub = node->create_publisher<px4_msgs::msg::SensorGps>(
        "/test_stale_px4/fmu/out/vehicle_gps_position", rclcpp::QoS(1).best_effort());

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
    gps.jamming_state = px4_msgs::msg::SensorGps::JAMMING_STATE_WARNING;
    gps.spoofing_state = px4_msgs::msg::SensorGps::SPOOFING_STATE_INDICATED;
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
        "/d_kill_t1_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
        "/d_kill_t2_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
        "/d_kill_t3_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
        "/d_kill_t5_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
        "/d_kill_t6_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
            "/d_kill_noack_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());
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
