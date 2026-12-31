#include "drone_core/utils/px4_topic.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "drone_core/drone_controller.hpp"
#include <px4_msgs/msg/home_position.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <drone_interfaces/msg/patrol_plan.hpp>
#include <drone_interfaces/msg/patrol_status.hpp>
#include <drone_interfaces/msg/waypoint.hpp>
#include <drone_interfaces/srv/get_mission_status.hpp>
#include <drone_interfaces/srv/get_state.hpp>
#include <drone_interfaces/srv/mission_control.hpp>
#include <drone_interfaces/srv/upload_mission.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

namespace {

class ScopedTempDir {
public:
    ScopedTempDir() {
        char tmpl[] = "/tmp/dc_mc_test_XXXXXX";
        char* d = ::mkdtemp(tmpl);
        if (d) {
            path_ = d;
        }
    }
    ~ScopedTempDir() {
        if (!path_.empty()) {
            ::rmdir(path_.c_str());
        }
    }
    const std::string& path() const { return path_; }

private:
    std::string path_;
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

TEST(MissionControlTest, GotoItemIsRefusedAndSendsNoPx4Command) {
    ScopedTempDir tmp;
    ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);

    auto ctrl_node = std::make_shared<rclcpp::Node>("test_mc_ctrl_node");
    auto px4_node = std::make_shared<rclcpp::Node>("test_mc_px4_node");
    auto client_node = std::make_shared<rclcpp::Node>("test_mc_client_node");
    const std::vector<rclcpp::Node::SharedPtr> nodes{ctrl_node, px4_node, client_node};

    std::mutex mu;
    std::vector<uint32_t> commands_received;
    auto cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
        "/d_mc_px4/fmu/vehicle_command",
        [&](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
            std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
            std::lock_guard<std::mutex> lock(mu);
            commands_received.push_back(req->request.command);
            res->reply.command = req->request.command;
            res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        });

    auto status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/d_mc_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());

    DroneController ctrl(ctrl_node.get(), "d_mc", "/d_mc_px4/fmu/", 1);

    px4_msgs::msg::VehicleStatus vs{};
    vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    vs.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.nav_state_user_intention = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    vs.takeoff_time = 0;
    status_pub->publish(vs);

    auto upload_client = client_node->create_client<drone_interfaces::srv::UploadMission>("/d_mc/upload_mission");
    auto mc_client = client_node->create_client<drone_interfaces::srv::MissionControl>("/d_mc/mission_control");
    auto status_client =
        client_node->create_client<drone_interfaces::srv::GetMissionStatus>("/d_mc/get_mission_status");

    ASSERT_TRUE(spin_nodes_until(nodes, [&]() {
        return ctrl.get_arming_state() == ArmingState::DISARMED &&
               ctrl.get_nav_state() == NavState::AUTO_LOITER &&
               upload_client->service_is_ready() &&
               mc_client->service_is_ready() &&
               status_client->service_is_ready();
    }));

    auto upload_req = std::make_shared<drone_interfaces::srv::UploadMission::Request>();
    upload_req->cruise_speed = 0.0f;
    for (int i = 0; i < 2; ++i) {
        drone_interfaces::msg::Waypoint wp{};
        wp.command = 16;
        wp.frame = 1;
        wp.latitude = 10.0 * (i + 1);
        wp.longitude = 5.0 * i;
        wp.altitude = -15.0f;
        wp.acceptance_radius = 2.0f;
        wp.hold_time = 0.0f;
        wp.autocontinue = true;
        upload_req->waypoints.push_back(wp);
    }

    auto upload_fut = upload_client->async_send_request(upload_req);
    ASSERT_TRUE(spin_nodes_until(nodes, [&]() {
        return upload_fut.wait_for(0s) == std::future_status::ready;
    }));
    const auto upload_res = upload_fut.get();
    ASSERT_TRUE(upload_res->success);
    EXPECT_EQ(upload_res->mission_id, 1u);

    auto mc_req = std::make_shared<drone_interfaces::srv::MissionControl::Request>();
    mc_req->command = "GOTO_ITEM";
    mc_req->item_index = 1;

    auto mc_fut = mc_client->async_send_request(mc_req);
    ASSERT_TRUE(spin_nodes_until(nodes, [&]() {
        return mc_fut.wait_for(0s) == std::future_status::ready;
    }));
    const auto mc_res = mc_fut.get();

    spin_nodes_until(nodes, []() { return false; }, 300ms);

    EXPECT_FALSE(mc_res->success);
    EXPECT_EQ(mc_res->message, "GOTO_ITEM is not supported: missions run from START/RESUME in PATROL");
    EXPECT_EQ(mc_res->current_item, 0u);
    EXPECT_EQ(mc_res->total_items, 2u);

    {
        std::lock_guard<std::mutex> lock(mu);
        EXPECT_TRUE(commands_received.empty())
            << "Expected 0 PX4 vehicle commands, received " << commands_received.size()
            << " (first command=" << (commands_received.empty() ? 0u : commands_received.front()) << ")";
    }

    auto st_req = std::make_shared<drone_interfaces::srv::GetMissionStatus::Request>();
    auto st_fut = status_client->async_send_request(st_req);
    ASSERT_TRUE(spin_nodes_until(nodes, [&]() {
        return st_fut.wait_for(0s) == std::future_status::ready;
    }));
    const auto st_res = st_fut.get();
    EXPECT_TRUE(st_res->success);
    EXPECT_TRUE(st_res->mission_valid);
    EXPECT_FALSE(st_res->mission_running);
    EXPECT_FALSE(st_res->mission_finished);
    EXPECT_FALSE(st_res->mission_failed);
    EXPECT_FALSE(st_res->mission_paused);
    EXPECT_EQ(st_res->current_item, 0u);
    EXPECT_EQ(st_res->total_items, 2u);
    EXPECT_FLOAT_EQ(st_res->mission_progress, 0.0f);
}

namespace {

drone_interfaces::msg::Waypoint make_local_waypoint(double north_m, double east_m, float down_m = -30.0f) {
    drone_interfaces::msg::Waypoint wp{};
    wp.command = 16;
    wp.frame = 1;
    wp.latitude = north_m;
    wp.longitude = east_m;
    wp.altitude = down_m;
    wp.yaw = 0.0f;
    wp.acceptance_radius = 2.0f;
    wp.hold_time = 0.0f;
    wp.autocontinue = true;
    return wp;
}

// Exact item list built by fleet_api cmd_patrol (2 points x 1 loop + final RTL item).
std::vector<drone_interfaces::msg::Waypoint> make_fleet_api_patrol_items() {
    std::vector<drone_interfaces::msg::Waypoint> items;
    items.push_back(make_local_waypoint(20.0, 0.0, -30.0f));
    items.push_back(make_local_waypoint(20.0, 20.0, -30.0f));
    drone_interfaces::msg::Waypoint rtl{};
    rtl.command = 20;
    rtl.frame = 1;
    rtl.latitude = 0.0;
    rtl.longitude = 0.0;
    rtl.altitude = 0.0f;
    rtl.yaw = 0.0f;
    rtl.acceptance_radius = 0.0f;
    rtl.hold_time = 0.0f;
    rtl.autocontinue = true;
    items.push_back(rtl);
    return items;
}

struct UploadHarness {
    ScopedTempDir tmp;
    std::string drone_name;
    rclcpp::Node::SharedPtr ctrl_node;
    rclcpp::Node::SharedPtr client_node;
    std::vector<rclcpp::Node::SharedPtr> nodes;
    std::unique_ptr<DroneController> ctrl;
    rclcpp::Client<drone_interfaces::srv::UploadMission>::SharedPtr upload_client;
    rclcpp::Client<drone_interfaces::srv::GetMissionStatus>::SharedPtr status_client;

    UploadHarness() {
        static std::atomic<int> seq{0};
        const int id = ++seq;
        ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);
        drone_name = "d_up_" + std::to_string(id);
        ctrl_node = std::make_shared<rclcpp::Node>("test_up_ctrl_" + std::to_string(id));
        client_node = std::make_shared<rclcpp::Node>("test_up_client_" + std::to_string(id));
        nodes = {ctrl_node, client_node};
        ctrl = std::make_unique<DroneController>(ctrl_node.get(), drone_name, "/" + drone_name + "_px4/fmu/", 1);
        upload_client =
            client_node->create_client<drone_interfaces::srv::UploadMission>("/" + drone_name + "/upload_mission");
        status_client = client_node->create_client<drone_interfaces::srv::GetMissionStatus>(
            "/" + drone_name + "/get_mission_status");
    }

    template <typename StatusPred>
    bool wait_mission_status(StatusPred pred, std::chrono::milliseconds timeout = 2500ms) {
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < timeout) {
            const auto st = get_status();
            if (st && pred(*st)) {
                return true;
            }
            spin_nodes_until(nodes, []() { return false; }, 25ms);
        }
        const auto st = get_status();
        return st && pred(*st);
    }

    bool wait_ready() {
        return spin_nodes_until(nodes, [&]() {
            return upload_client->service_is_ready() && status_client->service_is_ready();
        });
    }

    drone_interfaces::srv::UploadMission::Response::SharedPtr upload(
        const std::vector<drone_interfaces::msg::Waypoint>& waypoints, float cruise_speed = 0.0f) {
        auto req = std::make_shared<drone_interfaces::srv::UploadMission::Request>();
        req->waypoints = waypoints;
        req->cruise_speed = cruise_speed;
        auto fut = upload_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }

    drone_interfaces::srv::GetMissionStatus::Response::SharedPtr get_status() {
        auto req = std::make_shared<drone_interfaces::srv::GetMissionStatus::Request>();
        auto fut = status_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }
};

struct RefusalCase {
    const char* name;
    std::vector<drone_interfaces::msg::Waypoint> waypoints;
    std::string expected_reason;
};

std::vector<RefusalCase> make_refusal_cases() {
    std::vector<RefusalCase> cases;

    {
        auto wp = make_local_waypoint(30.2, -97.7, 250.0f);
        wp.frame = 0;
        cases.push_back({"Frame0Global", {wp}, "item 0: frame 0 not supported (only 1 = MAV_FRAME_LOCAL_NED)"});
    }
    {
        auto wp0 = make_local_waypoint(10.0, 0.0, -20.0f);
        auto wp1 = make_local_waypoint(20.0, 5.0, -20.0f);
        wp1.frame = 3;
        cases.push_back(
            {"Frame3GlobalRelAlt", {wp0, wp1}, "item 1: frame 3 not supported (only 1 = MAV_FRAME_LOCAL_NED)"});
    }
    {
        auto wp = make_local_waypoint(10.0, 0.0, -20.0f);
        wp.command = 22;
        cases.push_back({"Command22Takeoff", {wp}, "item 0: command 22 not supported"});
    }
    {
        drone_interfaces::msg::Waypoint rtl{};
        rtl.command = 20;
        rtl.frame = 1;
        rtl.autocontinue = true;
        auto wp1 = make_local_waypoint(10.0, 0.0, -20.0f);
        cases.push_back({"RtlNotLast", {rtl, wp1}, "item 0: command 20 must be the last item"});
    }
    {
        drone_interfaces::msg::Waypoint land{};
        land.command = 21;
        land.frame = 1;
        land.autocontinue = true;
        auto wp1 = make_local_waypoint(10.0, 0.0, -20.0f);
        cases.push_back({"LandNotLast", {land, wp1}, "item 0: command 21 must be the last item"});
    }
    {
        auto wp = make_local_waypoint(std::numeric_limits<double>::quiet_NaN(), 0.0, -20.0f);
        cases.push_back({"NanLatitude", {wp}, "item 0: position not finite"});
    }
    {
        auto wp = make_local_waypoint(10.0, 0.0, std::numeric_limits<float>::infinity());
        cases.push_back({"InfAltitude", {wp}, "item 0: position not finite"});
    }
    {
        auto wp = make_local_waypoint(10.0, 0.0, -20.0f);
        wp.autocontinue = false;
        cases.push_back({"AutocontinueFalse", {wp}, "item 0: autocontinue=false not supported"});
    }
    {
        auto wp = make_local_waypoint(10.0, 0.0, -20.0f);
        wp.hold_time = -1.0f;
        cases.push_back({"NegativeHoldTime", {wp}, "item 0: hold_time must be finite and >= 0"});
    }
    {
        auto wp = make_local_waypoint(10.0, 0.0, -20.0f);
        wp.acceptance_radius = std::numeric_limits<float>::quiet_NaN();
        cases.push_back({"NanRadius", {wp}, "item 0: acceptance_radius not finite"});
    }

    return cases;
}

class MissionUploadRefusalTest : public ::testing::TestWithParam<RefusalCase> {};

}  // namespace

TEST(MissionControlTest, FleetApiPatrolItemListIsAccepted) {
    UploadHarness h;
    ASSERT_TRUE(h.wait_ready());

    const auto res = h.upload(make_fleet_api_patrol_items(), 0.0f);
    ASSERT_NE(res, nullptr);
    EXPECT_TRUE(res->success);
    EXPECT_EQ(res->message, "Mission uploaded successfully");
    EXPECT_EQ(res->mission_id, 1u);
    EXPECT_FLOAT_EQ(res->cruise_speed_used, 5.0f);

    const auto st = h.get_status();
    ASSERT_NE(st, nullptr);
    EXPECT_TRUE(st->success);
    EXPECT_TRUE(st->mission_valid);
    EXPECT_EQ(st->mission_id, 1u);
    EXPECT_EQ(st->total_items, 3u);
    EXPECT_EQ(st->current_item, 0u);
}

// A cruise speed outside DroneOS's patrol speed range is refused, not clamped; the stored mission is kept.
TEST(MissionControlTest, CruiseSpeedOutOfRangeIsRefused) {
    UploadHarness h;
    ASSERT_TRUE(h.wait_ready());
    const auto ok = h.upload(make_fleet_api_patrol_items(), 6.0f);
    ASSERT_NE(ok, nullptr);
    ASSERT_TRUE(ok->success);
    for (float speed : {12.0f, 0.5f}) {
        const auto res = h.upload(make_fleet_api_patrol_items(), speed);
        ASSERT_NE(res, nullptr);
        EXPECT_FALSE(res->success);
        EXPECT_NE(res->message.find("outside DroneOS's 1-10 m/s patrol speed range"), std::string::npos) << res->message;
        EXPECT_EQ(res->mission_id, 1u);
        EXPECT_FLOAT_EQ(res->cruise_speed_used, 6.0f);
    }
}

TEST_P(MissionUploadRefusalTest, RefusesInvalidItemAndPreservesPriorMission) {
    const RefusalCase& tc = GetParam();
    UploadHarness h;
    ASSERT_TRUE(h.wait_ready());

    // Refusal before any mission is stored leaves mission_id=0 and status invalid.
    const auto res0 = h.upload(tc.waypoints, 8.0f);
    ASSERT_NE(res0, nullptr);
    EXPECT_FALSE(res0->success);
    EXPECT_EQ(res0->message, tc.expected_reason);
    EXPECT_EQ(res0->mission_id, 0u);
    EXPECT_FLOAT_EQ(res0->cruise_speed_used, 5.0f);

    const auto st0 = h.get_status();
    ASSERT_NE(st0, nullptr);
    EXPECT_FALSE(st0->mission_valid);
    EXPECT_EQ(st0->mission_id, 0u);
    EXPECT_EQ(st0->total_items, 0u);

    // Store a valid fleet_api-shaped mission; mission_id must still start at 1.
    const auto ok1 = h.upload(make_fleet_api_patrol_items(), 6.0f);
    ASSERT_NE(ok1, nullptr);
    ASSERT_TRUE(ok1->success);
    EXPECT_EQ(ok1->mission_id, 1u);
    EXPECT_FLOAT_EQ(ok1->cruise_speed_used, 6.0f);

    // Refusal after storing mission 1 leaves mission_id, total_items, cruise_speed, and id counter untouched.
    const auto res1 = h.upload(tc.waypoints, 9.0f);
    ASSERT_NE(res1, nullptr);
    EXPECT_FALSE(res1->success);
    EXPECT_EQ(res1->message, tc.expected_reason);
    EXPECT_EQ(res1->mission_id, 1u);
    EXPECT_FLOAT_EQ(res1->cruise_speed_used, 6.0f);

    const auto st1 = h.get_status();
    ASSERT_NE(st1, nullptr);
    EXPECT_TRUE(st1->mission_valid);
    EXPECT_EQ(st1->mission_id, 1u);
    EXPECT_EQ(st1->total_items, 3u);

    // Next valid upload gets mission_id=2 (refused upload did not advance next_mission_id).
    drone_interfaces::msg::Waypoint land{};
    land.command = 21;
    land.frame = 1;
    land.altitude = std::numeric_limits<float>::quiet_NaN();  // ignored on LAND
    land.acceptance_radius = -1.0f;                           // <= 0 means default 2.0 m
    land.hold_time = 0.0f;
    land.autocontinue = true;
    const auto ok2 = h.upload({make_local_waypoint(15.0, -5.0, -25.0f), land}, 0.0f);
    ASSERT_NE(ok2, nullptr);
    ASSERT_TRUE(ok2->success);
    EXPECT_EQ(ok2->mission_id, 2u);
}

INSTANTIATE_TEST_SUITE_P(RefusedUploads, MissionUploadRefusalTest,
                         ::testing::ValuesIn(make_refusal_cases()),
                         [](const ::testing::TestParamInfo<RefusalCase>& info) { return info.param.name; });

namespace {

struct RecordedPx4Command {
    px4_msgs::msg::VehicleCommand cmd;
    std::chrono::steady_clock::time_point rx_time;
};

struct AirbornePatrolHarness {
    ScopedTempDir tmp;
    std::string drone_name;
    rclcpp::Node::SharedPtr ctrl_node;
    rclcpp::Node::SharedPtr px4_node;
    rclcpp::Node::SharedPtr client_node;
    std::vector<rclcpp::Node::SharedPtr> nodes;

    std::mutex mu;
    std::vector<RecordedPx4Command> commands;
    std::atomic<int> offboard_mode_msgs{0};
    std::atomic<uint8_t> sim_nav_state{px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER};
    std::atomic<bool> publish_patrol_hb{false};
    std::atomic<bool> publish_home{true};
    std::atomic<bool> sim_home_valid{true};
    std::atomic<uint32_t> sim_home_update_count{1};
    std::atomic<bool> sim_in_air{true};          // !vehicle_land_detected.landed
    std::atomic<bool> sim_flags{true};           // false: stop publishing vehicle_land_detected
    std::atomic<uint64_t> sim_takeoff_time{1000};
    uint8_t patrol_nav_state{23};

    rclcpp::Service<px4_msgs::srv::VehicleCommand>::SharedPtr cmd_srv;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr lpos_pub;
    rclcpp::Publisher<px4_msgs::msg::HomePosition>::SharedPtr home_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr flags_pub;
    rclcpp::Subscription<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_sub;
    rclcpp::Publisher<drone_interfaces::msg::PatrolStatus>::SharedPtr patrol_status_pub;
    rclcpp::Subscription<drone_interfaces::msg::PatrolPlan>::SharedPtr patrol_plan_sub;
    rclcpp::TimerBase::SharedPtr px4_timer;
    rclcpp::TimerBase::SharedPtr patrol_timer;

    std::vector<drone_interfaces::msg::PatrolPlan> received_plans;
    std::vector<std::chrono::steady_clock::time_point> plan_rx_times;

    std::unique_ptr<DroneController> ctrl;
    rclcpp::Client<drone_interfaces::srv::UploadMission>::SharedPtr upload_client;
    rclcpp::Client<drone_interfaces::srv::MissionControl>::SharedPtr mc_client;
    rclcpp::Client<drone_interfaces::srv::GetMissionStatus>::SharedPtr status_client;
    rclcpp::Client<drone_interfaces::srv::GetState>::SharedPtr state_client;
    rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr px4_cmd_probe;

    explicit AirbornePatrolHarness(bool with_patrol = false, bool with_home = true) {
        static std::atomic<int> seq{0};
        const int id = ++seq;
        ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);
        drone_name = "d_patrol_" + std::to_string(id);
        const std::string px4_ns = "/" + drone_name + "_px4/fmu/";

        ctrl_node = std::make_shared<rclcpp::Node>("test_patrol_ctrl_" + std::to_string(id));
        px4_node = std::make_shared<rclcpp::Node>("test_patrol_px4_" + std::to_string(id));
        client_node = std::make_shared<rclcpp::Node>("test_patrol_client_" + std::to_string(id));
        nodes = {ctrl_node, px4_node, client_node};

        cmd_srv = px4_node->create_service<px4_msgs::srv::VehicleCommand>(
            px4_ns + "vehicle_command",
            [this](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
                   std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
                {
                    std::lock_guard<std::mutex> lock(mu);
                    commands.push_back({req->request, std::chrono::steady_clock::now()});
                }
                res->reply.command = req->request.command;
                res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
            });

        status_pub = px4_node->create_publisher<px4_msgs::msg::VehicleStatus>(drone_core::px4_topic<px4_msgs::msg::VehicleStatus>(px4_ns, "out/vehicle_status"), rclcpp::QoS(1).best_effort());
        lpos_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(drone_core::px4_topic<px4_msgs::msg::VehicleLocalPosition>(px4_ns, "out/vehicle_local_position"), rclcpp::QoS(1).best_effort());
        home_pub = px4_node->create_publisher<px4_msgs::msg::HomePosition>(drone_core::px4_topic<px4_msgs::msg::HomePosition>(px4_ns, "out/home_position"), rclcpp::QoS(1).best_effort());
        flags_pub = px4_node->create_publisher<px4_msgs::msg::VehicleLandDetected>(drone_core::px4_topic<px4_msgs::msg::VehicleLandDetected>(px4_ns, "out/vehicle_land_detected"), rclcpp::QoS(1).best_effort());
        offboard_sub = px4_node->create_subscription<px4_msgs::msg::OffboardControlMode>(drone_core::px4_topic<px4_msgs::msg::OffboardControlMode>(px4_ns, "in/offboard_control_mode"),
            rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 5)).best_effort(),
            [this](const px4_msgs::msg::OffboardControlMode::SharedPtr) {
                offboard_mode_msgs.fetch_add(1, std::memory_order_relaxed);
            });

        patrol_status_pub = px4_node->create_publisher<drone_interfaces::msg::PatrolStatus>(
            "/" + drone_name + "/patrol/status", rclcpp::QoS(10).reliable());
        patrol_plan_sub = client_node->create_subscription<drone_interfaces::msg::PatrolPlan>(
            "/" + drone_name + "/patrol/plan", rclcpp::QoS(1).reliable().transient_local(),
            [this](const drone_interfaces::msg::PatrolPlan::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(mu);
                received_plans.push_back(*msg);
                plan_rx_times.push_back(std::chrono::steady_clock::now());
            });

        ctrl = std::make_unique<DroneController>(ctrl_node.get(), drone_name, px4_ns, 1);

        publish_patrol_hb.store(with_patrol);
        publish_home.store(with_home);
        publish_px4_telemetry();
        px4_timer = px4_node->create_wall_timer(100ms, [this]() { publish_px4_telemetry(); });
        patrol_timer = px4_node->create_wall_timer(200ms, [this]() {
            if (!publish_patrol_hb.load()) {
                return;
            }
            drone_interfaces::msg::PatrolStatus ps{};
            ps.stamp = px4_node->get_clock()->now();
            ps.registered = true;
            ps.nav_state = patrol_nav_state;
            ps.mode_name = "PATROL";
            ps.state = "IDLE";
            patrol_status_pub->publish(ps);
        });

        upload_client =
            client_node->create_client<drone_interfaces::srv::UploadMission>("/" + drone_name + "/upload_mission");
        mc_client =
            client_node->create_client<drone_interfaces::srv::MissionControl>("/" + drone_name + "/mission_control");
        status_client = client_node->create_client<drone_interfaces::srv::GetMissionStatus>(
            "/" + drone_name + "/get_mission_status");
        state_client = client_node->create_client<drone_interfaces::srv::GetState>("/" + drone_name + "/get_state");
        px4_cmd_probe = client_node->create_client<px4_msgs::srv::VehicleCommand>(px4_ns + "vehicle_command");
    }

    void publish_px4_telemetry() {
        px4_msgs::msg::VehicleStatus vs{};
        vs.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        const uint8_t nav = sim_nav_state.load();
        vs.nav_state = nav;
        vs.nav_state_user_intention = nav;
        vs.takeoff_time = sim_takeoff_time.load();
        vs.pre_flight_checks_pass = true;
        status_pub->publish(vs);

        if (sim_flags.load()) {
            px4_msgs::msg::VehicleLandDetected f{};
            f.landed = !sim_in_air.load();   // PX4's land detector
            flags_pub->publish(f);
        }

        px4_msgs::msg::VehicleLocalPosition lpos{};
        lpos.xy_valid = true;
        lpos.z_valid = true;
        lpos.v_xy_valid = true;
        lpos.v_z_valid = true;
        lpos.heading_good_for_control = true;
        lpos.x = 0.0f;
        lpos.y = 0.0f;
        lpos.z = -30.0f;
        lpos.heading = 0.0f;
        lpos_pub->publish(lpos);

        if (publish_home.load()) {
            px4_msgs::msg::HomePosition hp{};
            hp.lat = 47.3977419;
            hp.lon = 8.5455938;
            hp.alt = 488.25f;
            hp.x = 0.0f;
            hp.y = 0.0f;
            hp.z = 0.0f;
            const bool valid = sim_home_valid.load();
            hp.valid_hpos = valid;
            hp.valid_alt = valid;
            hp.valid_lpos = valid;
            hp.update_count = sim_home_update_count.load();
            home_pub->publish(hp);
        }
    }

    template <typename StatePred>
    bool wait_drone_state(StatePred pred, std::chrono::milliseconds timeout = 2500ms) {
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < timeout) {
            const auto st = get_drone_state();
            if (st && pred(*st)) {
                return true;
            }
            spin_nodes_until(nodes, []() { return false; }, 25ms);
        }
        const auto st = get_drone_state();
        return st && pred(*st);
    }

    template <typename StatusPred>
    bool wait_mission_status(StatusPred pred, std::chrono::milliseconds timeout = 2500ms) {
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < timeout) {
            const auto st = get_status();
            if (st && pred(*st)) {
                return true;
            }
            spin_nodes_until(nodes, []() { return false; }, 25ms);
        }
        const auto st = get_status();
        return st && pred(*st);
    }

    bool wait_ready() {
        if (!spin_nodes_until(nodes, [this]() {
                return ctrl->get_arming_state() == ArmingState::ARMED &&
                       ctrl->get_nav_state() == NavState::AUTO_LOITER &&
                       upload_client->service_is_ready() &&
                       mc_client->service_is_ready() &&
                       status_client->service_is_ready() &&
                       state_client->service_is_ready() &&
                       px4_cmd_probe->service_is_ready();
            })) {
            return false;
        }
        return wait_drone_state([this](const drone_interfaces::srv::GetState::Response& st) {
            const bool home_ready = !publish_home.load() || st.home_valid == sim_home_valid.load();
            return st.position_valid && st.arming_state == "ARMED" && st.landing_state == "AIRBORNE" && home_ready;
        });
    }

    drone_interfaces::srv::GetState::Response::SharedPtr get_drone_state() {
        auto req = std::make_shared<drone_interfaces::srv::GetState::Request>();
        auto fut = state_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }

    drone_interfaces::srv::UploadMission::Response::SharedPtr upload(
        const std::vector<drone_interfaces::msg::Waypoint>& waypoints, float cruise_speed = 0.0f) {
        auto req = std::make_shared<drone_interfaces::srv::UploadMission::Request>();
        req->waypoints = waypoints;
        req->cruise_speed = cruise_speed;
        auto fut = upload_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }

    drone_interfaces::srv::MissionControl::Response::SharedPtr control(const std::string& cmd) {
        auto req = std::make_shared<drone_interfaces::srv::MissionControl::Request>();
        req->command = cmd;
        auto fut = mc_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }

    drone_interfaces::srv::GetMissionStatus::Response::SharedPtr get_status() {
        auto req = std::make_shared<drone_interfaces::srv::GetMissionStatus::Request>();
        auto fut = status_client->async_send_request(req);
        if (!spin_nodes_until(nodes, [&]() { return fut.wait_for(0s) == std::future_status::ready; })) {
            return nullptr;
        }
        return fut.get();
    }

    std::vector<RecordedPx4Command> snapshot_commands() {
        std::lock_guard<std::mutex> lock(mu);
        return commands;
    }

    void clear_commands() {
        std::lock_guard<std::mutex> lock(mu);
        commands.clear();
    }
};

}  // namespace

TEST(MissionControlTest, StartWithoutPatrolIsRefusedAndSendsNoPx4Command) {
    AirbornePatrolHarness h(/*with_patrol=*/false);
    ASSERT_TRUE(h.wait_ready());

    const auto up = h.upload(make_fleet_api_patrol_items());
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    const auto res = h.control("START");
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_EQ(res->message,
              "START refused: PATROL mode is not available on " + h.drone_name +
                  " (drone_patrol not running or not registered with PX4)");

    // Spin for 1.5 s: legacy OFFBOARD fallback would engage OffboardControl and send DO_SET_MODE(6) at ~1.1 s.
    spin_nodes_until(h.nodes, []() { return false; }, 1500ms);

    const auto cmds = h.snapshot_commands();
    EXPECT_TRUE(cmds.empty())
        << "Expected 0 PX4 commands within 1.5 s, got " << cmds.size()
        << " (first cmd=" << (cmds.empty() ? 0u : cmds.front().cmd.command)
        << ", param2=" << (cmds.empty() ? 0.0f : cmds.front().cmd.param2) << ")";
    EXPECT_EQ(h.offboard_mode_msgs.load(), 0);

    const auto st = h.get_status();
    ASSERT_NE(st, nullptr);
    EXPECT_TRUE(st->mission_valid);
    EXPECT_FALSE(st->mission_running);
    EXPECT_FALSE(st->mission_finished);
    EXPECT_FALSE(st->mission_failed);
    EXPECT_FALSE(st->mission_paused);
    EXPECT_EQ(st->current_item, 0u);
    EXPECT_EQ(st->total_items, 3u);
}

TEST(MissionControlTest, ResumeWithoutPatrolIsRefusedAndSendsNoPx4Command) {
    AirbornePatrolHarness h(/*with_patrol=*/false);
    ASSERT_TRUE(h.wait_ready());

    const auto up = h.upload(make_fleet_api_patrol_items());
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    const auto res = h.control("RESUME");
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_EQ(res->message,
              "RESUME refused: PATROL mode is not available on " + h.drone_name +
                  " (drone_patrol not running or not registered with PX4)");

    spin_nodes_until(h.nodes, []() { return false; }, 1500ms);

    const auto cmds = h.snapshot_commands();
    EXPECT_TRUE(cmds.empty())
        << "Expected 0 PX4 commands within 1.5 s, got " << cmds.size()
        << " (first cmd=" << (cmds.empty() ? 0u : cmds.front().cmd.command)
        << ", param2=" << (cmds.empty() ? 0.0f : cmds.front().cmd.param2) << ")";
    EXPECT_EQ(h.offboard_mode_msgs.load(), 0);

    const auto st = h.get_status();
    ASSERT_NE(st, nullptr);
    EXPECT_TRUE(st->mission_valid);
    EXPECT_FALSE(st->mission_running);
    EXPECT_FALSE(st->mission_finished);
    EXPECT_FALSE(st->mission_failed);
    EXPECT_FALSE(st->mission_paused);
    EXPECT_EQ(st->current_item, 0u);
    EXPECT_EQ(st->total_items, 3u);
}

TEST(MissionControlTest, StartWithPatrolPublishesPlanThenSetNavState) {
    AirbornePatrolHarness h(/*with_patrol=*/true);
    ASSERT_TRUE(h.wait_ready());

    // Ensure at least one 5 Hz PatrolStatus heartbeat has arrived so PATROL is registered.
    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL";
    }));
    h.sim_nav_state.store(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER);
    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        return h.ctrl->get_nav_state() == NavState::AUTO_LOITER;
    }));
    h.clear_commands();

    // PX4's live MPC_XY_CRUISE (companion probe): PX4 flies Goto legs at min(requested, MPC_XY_CRUISE).
    auto companion = h.px4_node->create_publisher<std_msgs::msg::String>(
        "/" + h.drone_name + "/px4_companion_status", rclcpp::QoS(1).reliable().transient_local());
    std_msgs::msg::String cs;
    cs.data = R"({"px4_link_ok":true,"px4_params":{"MPC_XY_CRUISE":5}})";
    companion->publish(cs);
    double mpc = 0.0;
    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() { return h.ctrl->px4_param("MPC_XY_CRUISE", mpc); }));

    const auto uploaded = make_fleet_api_patrol_items();
    const auto up = h.upload(uploaded, 6.0f);
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    const auto res = h.control("START");
    ASSERT_NE(res, nullptr);
    ASSERT_TRUE(res->success) << res->message;

    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        std::lock_guard<std::mutex> lock(h.mu);
        return !h.received_plans.empty() && !h.commands.empty();
    }));

    drone_interfaces::msg::PatrolPlan plan;
    std::chrono::steady_clock::time_point plan_time;
    RecordedPx4Command nav_cmd;
    {
        std::lock_guard<std::mutex> lock(h.mu);
        ASSERT_EQ(h.received_plans.size(), 1u);
        plan = h.received_plans.front();
        plan_time = h.plan_rx_times.front();
        ASSERT_EQ(h.commands.size(), 1u);
        nav_cmd = h.commands.front();
    }

    EXPECT_EQ(plan.mission_id, 1u);
    EXPECT_EQ(plan.start_item, 0u);
    EXPECT_FLOAT_EQ(plan.cruise_speed, 6.0f);
    EXPECT_FLOAT_EQ(plan.effective_cruise_speed, 5.0f);
    EXPECT_TRUE(std::isnan(plan.takeoff_altitude_amsl));   // airborne: no takeoff altitude even with valid Home
    ASSERT_EQ(plan.points.size(), uploaded.size());
    EXPECT_FLOAT_EQ(plan.points[0].x, 20.0f);
    EXPECT_FLOAT_EQ(plan.points[0].y, 0.0f);
    EXPECT_FLOAT_EQ(plan.points[0].z, -30.0f);
    EXPECT_EQ(plan.points[0].command, 16u);
    EXPECT_FLOAT_EQ(plan.points[1].x, 20.0f);
    EXPECT_FLOAT_EQ(plan.points[1].y, 20.0f);
    EXPECT_FLOAT_EQ(plan.points[1].z, -30.0f);
    EXPECT_EQ(plan.points[1].command, 16u);
    EXPECT_EQ(plan.points[2].command, 20u);

    EXPECT_EQ(nav_cmd.cmd.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE);
    EXPECT_FLOAT_EQ(nav_cmd.cmd.param1, 23.0f);
    EXPECT_LE(plan_time, nav_cmd.rx_time);
}

// START is refused, with nothing sent to PX4, right after touchdown (armed, land detector: landed) and while the
// landed state is unknown (no vehicle_land_detected): "not airborne" would otherwise mean "take off first".
TEST(MissionControlTest, StartRefusedAfterTouchdownAndWhenLandedStateUnknown) {
    AirbornePatrolHarness h(/*with_patrol=*/true);
    ASSERT_TRUE(h.wait_ready());
    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL";
    }));
    h.sim_nav_state.store(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER);
    const auto up = h.upload(make_fleet_api_patrol_items(), 6.0f);
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    h.sim_in_air.store(false);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.arming_state == "ARMED" && st.landing_state == "LANDED";
    }));
    h.clear_commands();
    auto res = h.control("START");
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_NE(res->message.find("vehicle has landed"), std::string::npos) << res->message;

    h.sim_in_air.store(true);
    h.sim_flags.store(false);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.landing_state == "UNKNOWN" && !st.landed_state_valid;
    }, 4500ms));
    res = h.control("START");
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_NE(res->message.find("PX4 landed state unknown"), std::string::npos) << res->message;

    spin_nodes_until(h.nodes, []() { return false; }, 500ms);
    EXPECT_TRUE(h.snapshot_commands().empty());
    std::lock_guard<std::mutex> lock(h.mu);
    EXPECT_TRUE(h.received_plans.empty());
}

TEST(MissionControlTest, PauseRunningPatrolMissionSendsHoldAndMarksPaused) {
    AirbornePatrolHarness h(/*with_patrol=*/true);
    ASSERT_TRUE(h.wait_ready());

    // Confirm PATROL registration via get_state before starting in AUTO_LOITER.
    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL";
    }));
    h.sim_nav_state.store(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER);
    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        return h.ctrl->get_nav_state() == NavState::AUTO_LOITER;
    }));
    h.clear_commands();

    const auto up = h.upload(make_fleet_api_patrol_items());
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    const auto start_res = h.control("START");
    ASSERT_NE(start_res, nullptr);
    ASSERT_TRUE(start_res->success) << start_res->message;

    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        const auto cmds = h.snapshot_commands();
        return !cmds.empty() &&
               cmds.front().cmd.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;
    }));

    // Vehicle enters PATROL (nav_state = 23).
    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL";
    }));
    h.clear_commands();

    const auto pause_res = h.control("PAUSE");
    ASSERT_NE(pause_res, nullptr);
    EXPECT_TRUE(pause_res->success) << pause_res->message;

    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        return !h.snapshot_commands().empty();
    }));
    const auto cmds = h.snapshot_commands();
    ASSERT_EQ(cmds.size(), 1u);
    EXPECT_EQ(cmds.front().cmd.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
    EXPECT_FLOAT_EQ(cmds.front().cmd.param1, 1.0f);
    EXPECT_FLOAT_EQ(cmds.front().cmd.param2, 4.0f);
    EXPECT_FLOAT_EQ(cmds.front().cmd.param3, 3.0f);

    const auto st = h.get_status();
    ASSERT_NE(st, nullptr);
    EXPECT_TRUE(st->mission_valid);
    EXPECT_FALSE(st->mission_running);
    EXPECT_TRUE(st->mission_paused);
    EXPECT_FALSE(st->mission_failed);
    EXPECT_FALSE(st->mission_finished);
}

TEST(MissionControlTest, AirborneStartAndResumeRefusedWhenHomeInvalidAndAcceptedWhenHomeValid) {
    AirbornePatrolHarness h(/*with_patrol=*/true, /*with_home=*/false);
    ASSERT_TRUE(h.wait_ready());

    // Confirm PATROL registration via get_state before testing in AUTO_LOITER.
    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL" && !st.home_valid;
    }));
    h.sim_nav_state.store(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER);
    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        return h.ctrl->get_nav_state() == NavState::AUTO_LOITER;
    }));
    h.clear_commands();

    const auto up = h.upload(make_fleet_api_patrol_items(), 6.0f);
    ASSERT_NE(up, nullptr);
    ASSERT_TRUE(up->success);

    // 1. Airborne with no HomePosition received yet: refused cleanly, nothing sent.
    auto res = h.control("START");
    ASSERT_NE(res, nullptr);
    EXPECT_FALSE(res->success);
    EXPECT_NE(res->message.find("Mission refused: PX4 Home not valid (no home_position received)"), std::string::npos)
        << res->message;

    // 2. Airborne with invalid HomePosition flags: START and RESUME both refused cleanly.
    h.sim_home_valid.store(false);
    h.sim_home_update_count.store(2);
    h.publish_home.store(true);
    spin_nodes_until(h.nodes, []() { return false; }, 200ms);

    for (const char* cmd : {"START", "RESUME"}) {
        res = h.control(cmd);
        ASSERT_NE(res, nullptr);
        EXPECT_FALSE(res->success) << cmd;
        EXPECT_NE(res->message.find("Mission refused: PX4 Home not valid (PX4 Home not set"), std::string::npos)
            << res->message;
    }

    spin_nodes_until(h.nodes, []() { return false; }, 500ms);
    EXPECT_TRUE(h.snapshot_commands().empty());
    {
        std::lock_guard<std::mutex> lock(h.mu);
        EXPECT_TRUE(h.received_plans.empty());
    }
    const auto st_refused = h.get_status();
    ASSERT_NE(st_refused, nullptr);
    EXPECT_FALSE(st_refused->mission_running);
    EXPECT_FALSE(st_refused->mission_finished);
    EXPECT_FALSE(st_refused->mission_failed);

    // 3. Once PX4 Home becomes valid while airborne: START succeeds without setting a takeoff altitude.
    h.sim_home_valid.store(true);
    h.sim_home_update_count.store(3);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.home_valid;
    }));

    res = h.control("START");
    ASSERT_NE(res, nullptr);
    ASSERT_TRUE(res->success) << res->message;

    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        std::lock_guard<std::mutex> lock(h.mu);
        return !h.received_plans.empty() && !h.commands.empty();
    }));

    std::lock_guard<std::mutex> lock(h.mu);
    ASSERT_EQ(h.received_plans.size(), 1u);
    EXPECT_TRUE(std::isnan(h.received_plans.front().takeoff_altitude_amsl));
    ASSERT_EQ(h.commands.size(), 1u);
    EXPECT_EQ(h.commands.front().cmd.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE);
    EXPECT_FLOAT_EQ(h.commands.front().cmd.param1, 23.0f);
}

TEST(MissionControlTest, FinalRtlFailureAndFailsafeDeactivationFailMissionNeverMarkFinished) {
    AirbornePatrolHarness h(/*with_patrol=*/true);
    ASSERT_TRUE(h.wait_ready());

    h.sim_nav_state.store(23);
    ASSERT_TRUE(h.wait_drone_state([](const drone_interfaces::srv::GetState::Response& st) {
        return st.nav_state == "PATROL";
    }));
    h.sim_nav_state.store(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER);
    ASSERT_TRUE(spin_nodes_until(h.nodes, [&]() {
        return h.ctrl->get_nav_state() == NavState::AUTO_LOITER;
    }));

    auto publish_ps = [&](uint32_t mission_id, uint32_t plan_seq, const std::string& state, bool running,
                          bool finished, bool failed, const std::string& reason, uint16_t item) {
        drone_interfaces::msg::PatrolStatus ps{};
        ps.stamp = h.px4_node->get_clock()->now();
        ps.drone = h.drone_name;
        ps.registered = true;
        ps.nav_state = h.patrol_nav_state;
        ps.mode_name = "PATROL";
        ps.mission_id = mission_id;
        ps.plan_seq = plan_seq;
        ps.plan_valid = true;
        ps.state = state;
        ps.mission_running = running;
        ps.mission_finished = finished;
        ps.mission_failed = failed;
        ps.failure_reason = reason;
        ps.current_item = item;
        ps.total_items = 3;
        h.patrol_status_pub->publish(ps);
    };

    auto start_and_take_plan = [&]() -> drone_interfaces::msg::PatrolPlan {
        h.publish_patrol_hb.store(true);
        spin_nodes_until(h.nodes, []() { return false; }, 250ms);
        const size_t prev_plans = [&]() {
            std::lock_guard<std::mutex> lock(h.mu);
            return h.received_plans.size();
        }();
        h.clear_commands();
        const auto start_res = h.control("START");
        EXPECT_NE(start_res, nullptr);
        EXPECT_TRUE(start_res->success) << start_res->message;
        EXPECT_TRUE(spin_nodes_until(h.nodes, [&]() {
            std::lock_guard<std::mutex> lock(h.mu);
            return h.received_plans.size() > prev_plans && !h.commands.empty();
        }));
        h.publish_patrol_hb.store(false);   // test drives exact PatrolStatus transitions
        h.clear_commands();
        std::lock_guard<std::mutex> lock(h.mu);
        return h.received_plans.back();
    };

    // 1. Final RTL rejected by PX4 (mission_failed=true during RTL): mission fails, never marked finished.
    {
        const auto up = h.upload(make_fleet_api_patrol_items());
        ASSERT_NE(up, nullptr);
        ASSERT_TRUE(up->success);
        const auto plan = start_and_take_plan();

        publish_ps(plan.mission_id, plan.plan_seq, "RTL", /*running=*/true, /*finished=*/false, /*failed=*/false, "", 2);
        ASSERT_TRUE(h.wait_mission_status([](const drone_interfaces::srv::GetMissionStatus::Response& st) {
            return st.current_item == 2u && st.mission_running && !st.mission_finished;
        }));

        publish_ps(plan.mission_id, plan.plan_seq, "FAILED", /*running=*/false, /*finished=*/false, /*failed=*/true,
                   "RTL failed: Rejected", 2);
        ASSERT_TRUE(h.wait_mission_status([](const drone_interfaces::srv::GetMissionStatus::Response& st) {
            return st.mission_failed;
        }));
        const auto st = h.get_status();
        ASSERT_NE(st, nullptr);
        EXPECT_FALSE(st->mission_running);
        EXPECT_FALSE(st->mission_finished);
        EXPECT_FALSE(st->mission_paused);
        EXPECT_TRUE(st->mission_failed);
        EXPECT_EQ(st->failure_reason, "PATROL: RTL failed: Rejected");
        EXPECT_TRUE(h.snapshot_commands().empty());   // drone_patrol handles the fallback ladder
    }

    // 2. PX4 failsafe during final RTL (state="DEACTIVATED", failure_reason="PX4 failsafe"): mission fails, never finished.
    {
        const auto up = h.upload(make_fleet_api_patrol_items());
        ASSERT_NE(up, nullptr);
        ASSERT_TRUE(up->success);
        const auto plan = start_and_take_plan();

        publish_ps(plan.mission_id, plan.plan_seq, "RTL", /*running=*/true, /*finished=*/false, /*failed=*/false, "", 2);
        ASSERT_TRUE(h.wait_mission_status([](const drone_interfaces::srv::GetMissionStatus::Response& st) {
            return st.current_item == 2u && st.mission_running;
        }));

        publish_ps(plan.mission_id, plan.plan_seq, "DEACTIVATED", /*running=*/false, /*finished=*/false,
                   /*failed=*/false, "PX4 failsafe", 2);
        ASSERT_TRUE(h.wait_mission_status([](const drone_interfaces::srv::GetMissionStatus::Response& st) {
            return st.mission_failed;
        }));
        const auto st = h.get_status();
        ASSERT_NE(st, nullptr);
        EXPECT_FALSE(st->mission_running);
        EXPECT_FALSE(st->mission_finished);
        EXPECT_FALSE(st->mission_paused);
        EXPECT_TRUE(st->mission_failed);
        EXPECT_EQ(st->failure_reason, "PX4 left PATROL (PX4 failsafe)");
        EXPECT_TRUE(h.snapshot_commands().empty());
    }

    // 3. Non-failsafe handover during final RTL (e.g. LZ_CHECK took over -> DONE, mission_finished=true): mission finishes.
    {
        const auto up = h.upload(make_fleet_api_patrol_items());
        ASSERT_NE(up, nullptr);
        ASSERT_TRUE(up->success);
        const auto plan = start_and_take_plan();

        publish_ps(plan.mission_id, plan.plan_seq, "RTL", /*running=*/true, /*finished=*/false, /*failed=*/false, "", 2);
        publish_ps(plan.mission_id, plan.plan_seq, "DONE", /*running=*/false, /*finished=*/true, /*failed=*/false,
                   "landing handed to the landing-spot check", 2);
        ASSERT_TRUE(h.wait_mission_status([](const drone_interfaces::srv::GetMissionStatus::Response& st) {
            return st.mission_finished;
        }));
        const auto st = h.get_status();
        ASSERT_NE(st, nullptr);
        EXPECT_FALSE(st->mission_running);
        EXPECT_TRUE(st->mission_finished);
        EXPECT_FALSE(st->mission_failed);
        EXPECT_FLOAT_EQ(st->mission_progress, 1.0f);
    }
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
