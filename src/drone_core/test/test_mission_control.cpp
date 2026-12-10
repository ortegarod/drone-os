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
#include <drone_interfaces/msg/waypoint.hpp>
#include <drone_interfaces/srv/get_mission_status.hpp>
#include <drone_interfaces/srv/mission_control.hpp>
#include <drone_interfaces/srv/upload_mission.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>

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
        "/d_mc_px4/fmu/out/vehicle_status", rclcpp::QoS(1).best_effort());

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

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
