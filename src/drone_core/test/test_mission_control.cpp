#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdlib>
#include <future>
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

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
