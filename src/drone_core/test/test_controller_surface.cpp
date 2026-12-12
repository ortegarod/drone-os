#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "drone_core/drone_controller.hpp"

using namespace std::chrono_literals;

namespace {

class ScopedTempDir {
public:
    ScopedTempDir() {
        char tmpl[] = "/tmp/dc_surf_test_XXXXXX";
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

struct SurfaceHarness {
    ScopedTempDir tmp;
    std::string drone_name;
    std::string px4_ns;
    rclcpp::Node::SharedPtr ctrl_node;
    rclcpp::Node::SharedPtr probe_node;
    std::unique_ptr<DroneController> ctrl;

    explicit SurfaceHarness(const std::string& tag) {
        static std::atomic<int> seq{0};
        const int id = ++seq;
        ::setenv("DRONEOS_PX4_PARAMS_DIR", tmp.path().c_str(), 1);
        drone_name = "d_ctrl_surf_" + tag + "_" + std::to_string(id);
        px4_ns = "/" + drone_name + "_px4/fmu/";
        ctrl_node = std::make_shared<rclcpp::Node>("test_ctrl_surf_node_" + tag + "_" + std::to_string(id));
        probe_node = std::make_shared<rclcpp::Node>("test_probe_surf_node_" + tag + "_" + std::to_string(id));
        ctrl = std::make_unique<DroneController>(ctrl_node.get(), drone_name, px4_ns, 1);
    }
};

using ServiceMap = std::map<std::string, std::vector<std::string>>;

ServiceMap filter_drone_services(const ServiceMap& all_services, const std::string& drone_name) {
    const std::string prefix = "/" + drone_name + "/";
    ServiceMap out;
    for (const auto& kv : all_services) {
        if (kv.first.compare(0, prefix.size(), prefix) == 0) {
            out.emplace(kv.first, kv.second);
        }
    }
    return out;
}

}  // namespace

TEST(ControllerSurfaceTest, Px4TelemetryTopicsSubscribedOnce) {
    SurfaceHarness h("subs");

    const std::string failsafe_topic = h.px4_ns + "out/failsafe_flags";
    const std::string battery_topic = h.px4_ns + "out/battery_status";
    const std::string status_topic = h.px4_ns + "out/vehicle_status";

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(h.ctrl_node);
    exec.add_node(h.probe_node);

    using Counts = std::array<size_t, 3>;
    Counts last_counts{0, 0, 0};
    auto stable_since = std::chrono::steady_clock::now();
    const auto start = stable_since;
    constexpr auto kMaxWait = 1800ms;
    constexpr auto kStableWindow = 250ms;

    while (std::chrono::steady_clock::now() - start < kMaxWait) {
        exec.spin_some();
        const Counts ctrl_counts{
            h.ctrl_node->count_subscribers(failsafe_topic),
            h.ctrl_node->count_subscribers(battery_topic),
            h.ctrl_node->count_subscribers(status_topic),
        };
        const Counts probe_counts{
            h.probe_node->count_subscribers(failsafe_topic),
            h.probe_node->count_subscribers(battery_topic),
            h.probe_node->count_subscribers(status_topic),
        };
        const auto now = std::chrono::steady_clock::now();
        const bool non_zero = ctrl_counts[0] > 0 && ctrl_counts[1] > 0 && ctrl_counts[2] > 0;
        if (!non_zero || ctrl_counts != probe_counts || ctrl_counts != last_counts) {
            last_counts = ctrl_counts;
            stable_since = now;
        } else if (now - stable_since >= kStableWindow) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }

    EXPECT_EQ(h.ctrl_node->count_subscribers(failsafe_topic), 1u) << "topic: " << failsafe_topic;
    EXPECT_EQ(h.ctrl_node->count_subscribers(battery_topic), 1u) << "topic: " << battery_topic;
    EXPECT_EQ(h.ctrl_node->count_subscribers(status_topic), 1u) << "topic: " << status_topic;
}

TEST(ControllerSurfaceTest, OfferedServicesMatchExpectedInterface) {
    SurfaceHarness h("srvs");

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(h.ctrl_node);
    exec.add_node(h.probe_node);

    const std::string pfx = "/" + h.drone_name + "/";
    const ServiceMap expected{
        {pfx + "arm", {"std_srvs/srv/Trigger"}},
        {pfx + "disarm", {"std_srvs/srv/Trigger"}},
        {pfx + "flight_termination", {"std_srvs/srv/Trigger"}},
        {pfx + "get_mission_status", {"drone_interfaces/srv/GetMissionStatus"}},
        {pfx + "get_state", {"drone_interfaces/srv/GetState"}},
        {pfx + "goto_location", {"drone_interfaces/srv/GotoLocation"}},
        {pfx + "hold", {"std_srvs/srv/Trigger"}},
        {pfx + "kill", {"std_srvs/srv/Trigger"}},
        {pfx + "land", {"std_srvs/srv/Trigger"}},
        {pfx + "mission_control", {"drone_interfaces/srv/MissionControl"}},
        {pfx + "orbit", {"drone_interfaces/srv/Orbit"}},
        {pfx + "return_to_launch", {"std_srvs/srv/Trigger"}},
        {pfx + "set_offboard", {"std_srvs/srv/Trigger"}},
        {pfx + "set_position", {"drone_interfaces/srv/SetPosition"}},
        {pfx + "set_position_mode", {"std_srvs/srv/Trigger"}},
        {pfx + "takeoff", {"std_srvs/srv/Trigger"}},
        {pfx + "takeoff_to", {"drone_interfaces/srv/Takeoff"}},
        {pfx + "traffic_override", {"std_srvs/srv/Trigger"}},
        {pfx + "upload_mission", {"drone_interfaces/srv/UploadMission"}},
    };

    ServiceMap actual;
    auto stable_since = std::chrono::steady_clock::now();
    const auto start = stable_since;
    constexpr auto kMaxWait = 1800ms;
    constexpr auto kStableWindow = 250ms;

    while (std::chrono::steady_clock::now() - start < kMaxWait) {
        exec.spin_some();
        const ServiceMap ctrl_srvs = filter_drone_services(
            h.ctrl_node->get_service_names_and_types_by_node(h.ctrl_node->get_name(), h.ctrl_node->get_namespace()),
            h.drone_name);
        const ServiceMap probe_srvs = filter_drone_services(
            h.probe_node->get_service_names_and_types_by_node(h.ctrl_node->get_name(), h.ctrl_node->get_namespace()),
            h.drone_name);
        const auto now = std::chrono::steady_clock::now();
        if (ctrl_srvs.empty() || ctrl_srvs != probe_srvs || ctrl_srvs != actual) {
            actual = ctrl_srvs;
            stable_since = now;
        } else if (now - stable_since >= kStableWindow) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }

    EXPECT_EQ(actual, expected);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    const int ret = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return ret;
}
