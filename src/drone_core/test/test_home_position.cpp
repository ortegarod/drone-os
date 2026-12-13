#include "drone_core/utils/px4_topic.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "drone_core/drone_controller.hpp"
#include "drone_core/drone_state.hpp"
#include <drone_interfaces/msg/drone_state.hpp>
#include <drone_interfaces/srv/get_state.hpp>
#include <drone_interfaces/srv/goto_location.hpp>
#include <drone_interfaces/srv/orbit.hpp>
#include <drone_interfaces/srv/takeoff.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/home_position.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>

using namespace std::chrono_literals;

namespace {

template <typename Pred>
bool spin_nodes_until(const std::vector<rclcpp::Node::SharedPtr>& nodes, Pred pred,
                      std::chrono::milliseconds timeout = 2500ms) {
    rclcpp::executors::SingleThreadedExecutor exec;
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

px4_msgs::msg::HomePosition make_home() {
    px4_msgs::msg::HomePosition h{};
    h.lat = 47.3977419;
    h.lon = 8.5455938;
    h.alt = 488.25f;
    h.x = 20.0f;
    h.y = -1.5f;
    h.z = -0.75f;
    h.valid_hpos = true;
    h.valid_alt = true;
    h.valid_lpos = true;
    h.update_count = 3;
    return h;
}

px4_msgs::msg::VehicleLocalPosition make_lpos(float z) {
    px4_msgs::msg::VehicleLocalPosition l{};
    l.xy_valid = true;
    l.z_valid = true;
    l.x = 20.0f;
    l.y = -1.5f;
    l.z = z;
    return l;
}

}  // namespace

// Before PX4's home_position_v1 says anything (PX4 publishes it only on a change, with no sample for late joiners),
// Home comes from home_publisher's unversioned out/home_position; from PX4's first message on, only PX4's counts.
TEST(DroneStateHomeTest, Px4TopicWinsOverTheHomePublisherFallback) {
    auto node = std::make_shared<rclcpp::Node>("test_home_fallback_node");
    DroneState state(node.get(), "/t_hfb_px4/fmu/", "t_hfb");
    auto px4_pub = node->create_publisher<px4_msgs::msg::HomePosition>(
        "/t_hfb_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(),
        rclcpp::QoS(1).best_effort());
    auto fallback_pub = node->create_publisher<px4_msgs::msg::HomePosition>(
        "/t_hfb_px4/fmu/out/home_position", rclcpp::QoS(1).best_effort());
    ASSERT_NE(std::string(px4_pub->get_topic_name()), std::string(fallback_pub->get_topic_name()));

    auto fb = make_home();
    fb.update_count = 1;
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { fallback_pub->publish(fb); return state.get_home().valid; }));
    EXPECT_EQ(state.get_home().update_count, 1u);

    auto px4 = make_home();
    px4.lat = 47.40;
    px4.update_count = 7;
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { px4_pub->publish(px4); return state.get_home().update_count == 7u; }));
    EXPECT_DOUBLE_EQ(state.get_home().lat, 47.40);

    fb.valid_hpos = false;   // home_publisher's copy (stale, other counter) no longer counts
    for (int k = 0; k < 5; ++k) {
        fallback_pub->publish(fb);
        spin_nodes_until({node}, [] { return false; }, 50ms);
    }
    EXPECT_TRUE(state.get_home().valid);
    EXPECT_EQ(state.get_home().update_count, 7u);
}

// Home is valid only with all three PX4 flags; PX4 v1.18 publishes it only on a change, so its age doesn't count.
TEST(DroneStateHomeTest, ValidOnlyWithAllFlagsAndStaysValidWithoutRepeats) {
    auto node = std::make_shared<rclcpp::Node>("test_home_valid_node");
    DroneState state(node.get(), "/t_home_px4/fmu/", "t_home");
    auto home_pub = node->create_publisher<px4_msgs::msg::HomePosition>(
        "/t_home_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());

    DroneState::HomeData h = state.get_home();
    EXPECT_FALSE(h.valid);
    EXPECT_EQ(h.problem, "no home_position received");
    EXPECT_TRUE(std::isnan(h.lat));

    for (int missing = 0; missing < 3; ++missing) {
        auto m = make_home();
        m.update_count = 10 + missing;
        if (missing == 0) m.valid_hpos = false;
        if (missing == 1) m.valid_alt = false;
        if (missing == 2) m.valid_lpos = false;
        home_pub->publish(m);
        ASSERT_TRUE(spin_nodes_until({node}, [&]() { return state.get_home().update_count == m.update_count; }));
        h = state.get_home();
        EXPECT_FALSE(h.valid) << "flag " << missing;
        EXPECT_NE(h.problem.find("PX4 Home not set"), std::string::npos) << h.problem;
    }

    home_pub->publish(make_home());
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { return state.get_home().valid; }));
    h = state.get_home();
    EXPECT_EQ(h.problem, "");
    EXPECT_DOUBLE_EQ(h.lat, 47.3977419);
    EXPECT_DOUBLE_EQ(h.lon, 8.5455938);
    EXPECT_FLOAT_EQ(h.alt_amsl, 488.25f);
    EXPECT_FLOAT_EQ(h.x, 20.0f);
    EXPECT_FLOAT_EQ(h.y, -1.5f);
    EXPECT_FLOAT_EQ(h.z, -0.75f);
    EXPECT_EQ(h.update_count, 3u);

    // PX4 v1.18 publishes Home only when it changes (HomePosition.cpp:136-137): an old Home is still PX4's Home
    std::this_thread::sleep_for(5200ms);
    h = state.get_home();
    EXPECT_TRUE(h.valid);
    EXPECT_EQ(h.problem, "");
    EXPECT_DOUBLE_EQ(h.lat, 47.3977419);
}

// DroneState carries the Home fields; height_above_home = home_z - local_z, NaN while Home is invalid.
TEST(DroneStateHomeTest, DroneStateMessageCarriesHomeAndHeightAboveHome) {
    auto node = std::make_shared<rclcpp::Node>("test_home_msg_node");
    DroneState state(node.get(), "/t_hmsg_px4/fmu/", "t_hmsg");
    auto home_pub = node->create_publisher<px4_msgs::msg::HomePosition>(
        "/t_hmsg_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
    auto lpos_pub = node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/t_hmsg_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
    drone_interfaces::msg::DroneState latest;
    int count = 0;
    auto sub = node->create_subscription<drone_interfaces::msg::DroneState>(
        "/t_hmsg/drone_state", rclcpp::QoS(10).best_effort(),
        [&](const drone_interfaces::msg::DroneState::SharedPtr m) { latest = *m; ++count; });

    lpos_pub->publish(make_lpos(-15.75f));
    ASSERT_TRUE(spin_nodes_until({node}, [&]() { return count > 0 && latest.position_valid; }));
    EXPECT_FALSE(latest.home_valid);
    EXPECT_TRUE(std::isnan(latest.height_above_home));
    EXPECT_TRUE(std::isnan(latest.home_lat));

    home_pub->publish(make_home());
    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        lpos_pub->publish(make_lpos(-15.75f));
        return latest.home_valid;
    }));
    EXPECT_DOUBLE_EQ(latest.home_lat, 47.3977419);
    EXPECT_DOUBLE_EQ(latest.home_lon, 8.5455938);
    EXPECT_FLOAT_EQ(latest.home_alt_amsl, 488.25f);
    EXPECT_FLOAT_EQ(latest.home_x, 20.0f);
    EXPECT_FLOAT_EQ(latest.home_y, -1.5f);
    EXPECT_FLOAT_EQ(latest.home_z, -0.75f);
    EXPECT_EQ(latest.home_update_count, 3u);
    EXPECT_FLOAT_EQ(latest.height_above_home, 15.0f);   // -0.75 - (-15.75)

    auto m = make_home();
    m.valid_lpos = false;
    home_pub->publish(m);
    ASSERT_TRUE(spin_nodes_until({node}, [&]() {
        lpos_pub->publish(make_lpos(-15.75f));
        return !latest.home_valid;
    }));
    EXPECT_TRUE(std::isnan(latest.height_above_home));
}

// Controller: GetState has the Home fields; goto/orbit with an altitude are refused with the reason while Home is
// invalid and use Home's AMSL altitude once it is valid.
class HomeControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        node = std::make_shared<rclcpp::Node>("test_home_ctrl_node");
        px4 = std::make_shared<rclcpp::Node>("test_home_ctrl_px4");
        cmd_srv = px4->create_service<px4_msgs::srv::VehicleCommand>(
            "/t_hctl_px4/fmu/vehicle_command",
            [this](const std::shared_ptr<px4_msgs::srv::VehicleCommand::Request> req,
                   std::shared_ptr<px4_msgs::srv::VehicleCommand::Response> res) {
                std::lock_guard<std::mutex> lock(mu);
                cmds.push_back(req->request);
                res->reply.command = req->request.command;
                res->reply.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
                if (emulate_modes) emulate_px4(req->request, res->reply);
            });
        status_pub = px4->create_publisher<px4_msgs::msg::VehicleStatus>(
            "/t_hctl_px4/fmu/out/vehicle_status" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleStatus>(), rclcpp::QoS(1).best_effort());
        gpos_pub = px4->create_publisher<px4_msgs::msg::VehicleGlobalPosition>(
            "/t_hctl_px4/fmu/out/vehicle_global_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleGlobalPosition>(), rclcpp::QoS(1).best_effort());
        lpos_pub = px4->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
            "/t_hctl_px4/fmu/out/vehicle_local_position" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLocalPosition>(), rclcpp::QoS(1).best_effort());
        home_pub = px4->create_publisher<px4_msgs::msg::HomePosition>(
            "/t_hctl_px4/fmu/out/home_position" + drone_core::px4_topic_suffix<px4_msgs::msg::HomePosition>(), rclcpp::QoS(1).best_effort());
        flags_pub = px4->create_publisher<px4_msgs::msg::VehicleLandDetected>(
            "/t_hctl_px4/fmu/out/vehicle_land_detected" + drone_core::px4_topic_suffix<px4_msgs::msg::VehicleLandDetected>(), rclcpp::QoS(1).best_effort());
        goto_cli = px4->create_client<drone_interfaces::srv::GotoLocation>("/t_hctl/goto_location");
        orbit_cli = px4->create_client<drone_interfaces::srv::Orbit>("/t_hctl/orbit");
        state_cli = px4->create_client<drone_interfaces::srv::GetState>("/t_hctl/get_state");
        ctrl = std::make_unique<DroneController>(node.get(), "t_hctl", "/t_hctl_px4/fmu/", 1);

        ASSERT_TRUE(spin([&]() {
            publish_airborne();
            return ctrl->get_arming_state() == ArmingState::ARMED && goto_cli->service_is_ready() &&
                   orbit_cli->service_is_ready() && state_cli->service_is_ready() &&
                   probe->get_landing_state() == LandingState::AIRBORNE && global_ok();
        }));
    }

    bool global_ok() {
        double la, lo; float al;
        return probe->get_latest_global_position(la, lo, al);
    }

    void publish_airborne() {
        px4_msgs::msg::VehicleStatus vs{};
        vs.arming_state = sim_armed ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
                                    : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        vs.nav_state = sim_nav;
        vs.pre_flight_checks_pass = emulate_modes && !drone_core::safety::px4_mode_prevents_arming(sim_nav);
        vs.takeoff_time = sim_armed ? sim_takeoff_time : 0;
        status_pub->publish(vs);
        if (sim_flags) {
            px4_msgs::msg::VehicleLandDetected f{};
            f.landed = !sim_in_air;   // PX4 land detector
            flags_pub->publish(f);
        }
        px4_msgs::msg::VehicleGlobalPosition g{};
        g.lat_lon_valid = g.alt_valid = true;   // PX4 v1.18 publishes invalid ones too
        g.lat = 47.3979;
        g.lon = 8.5456;
        g.alt = 503.0f;
        g.eph = 0.5f;
        g.epv = 0.8f;
        gpos_pub->publish(g);
        lpos_pub->publish(make_lpos(-15.0f));
    }

    // PX4's mode and arming answers, as far as the takeoff/arm/land services need them (Commander.cpp:597-604, 785,
    // 1044, 1064): Hold, Takeoff and Land switch the mode; arming is denied in a mode that prevents it.
    void emulate_px4(const px4_msgs::msg::VehicleCommand& c, px4_msgs::msg::VehicleCommandAck& ack) {
        using VC = px4_msgs::msg::VehicleCommand;
        if (c.command == VC::VEHICLE_CMD_DO_SET_MODE && c.param2 == 4.0f && c.param3 == 3.0f) {
            if (!hold_ignored) sim_nav = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        } else if (c.command == VC::VEHICLE_CMD_NAV_TAKEOFF) {
            sim_nav = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
        } else if (c.command == VC::VEHICLE_CMD_NAV_LAND) {
            sim_nav = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
        } else if (c.command == VC::VEHICLE_CMD_COMPONENT_ARM_DISARM && c.param1 == 1.0f) {
            if (drone_core::safety::px4_mode_prevents_arming(sim_nav)) {
                ack.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;
            } else {
                sim_armed = true;
            }
        }
    }

    template <typename Pred>
    bool spin(Pred pred, std::chrono::milliseconds timeout = 2500ms) {
        return spin_nodes_until({node, px4, probe_node}, pred, timeout);
    }

    template <typename Fut>
    bool wait(Fut& fut, std::chrono::milliseconds timeout = 2500ms) {
        return spin([&]() {
            publish_airborne();
            return fut.wait_for(0s) == std::future_status::ready;
        }, timeout);
    }

    std::vector<px4_msgs::msg::VehicleCommand> commands(uint32_t id) {
        std::lock_guard<std::mutex> lock(mu);
        std::vector<px4_msgs::msg::VehicleCommand> out;
        for (const auto& c : cmds) if (c.command == id) out.push_back(c);
        return out;
    }

    // DroneController's DroneState is private; a second DroneState on the same topics sees the same data.
    rclcpp::Node::SharedPtr probe_node = std::make_shared<rclcpp::Node>("test_home_ctrl_probe");
    std::unique_ptr<DroneState> probe = std::make_unique<DroneState>(probe_node.get(), "/t_hctl_px4/fmu/", "t_hctl_probe");
    rclcpp::Node::SharedPtr node, px4;
    std::unique_ptr<DroneController> ctrl;
    std::mutex mu;
    std::vector<px4_msgs::msg::VehicleCommand> cmds;
    rclcpp::Service<px4_msgs::srv::VehicleCommand>::SharedPtr cmd_srv;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr gpos_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr lpos_pub;
    rclcpp::Publisher<px4_msgs::msg::HomePosition>::SharedPtr home_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr flags_pub;
    bool sim_in_air = true;
    bool sim_armed = true;
    bool sim_flags = true;
    uint64_t sim_takeoff_time = 1000000;
    uint8_t sim_nav = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
    bool emulate_modes = false;   // off: can_arm stays false and commands change nothing, as the older tests expect
    bool hold_ignored = false;
    rclcpp::Client<drone_interfaces::srv::GotoLocation>::SharedPtr goto_cli;
    rclcpp::Client<drone_interfaces::srv::Orbit>::SharedPtr orbit_cli;
    rclcpp::Client<drone_interfaces::srv::GetState>::SharedPtr state_cli;
};

TEST_F(HomeControllerTest, GotoAndOrbitWithAltitudeRefusedWhileHomeInvalid) {
    auto g = std::make_shared<drone_interfaces::srv::GotoLocation::Request>();
    g->frame = drone_interfaces::srv::GotoLocation::Request::FRAME_GLOBAL;
    g->latitude = 47.3980;
    g->longitude = 8.5456;
    g->altitude = 20.0f;
    auto gf = goto_cli->async_send_request(g);
    ASSERT_TRUE(wait(gf));
    auto gr = gf.get();
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("PX4 Home not valid (no home_position received)"), std::string::npos) << gr->message;

    auto o = std::make_shared<drone_interfaces::srv::Orbit::Request>();
    o->frame = drone_interfaces::srv::Orbit::Request::FRAME_GLOBAL;
    o->latitude = 47.3980;
    o->longitude = 8.5456;
    o->radius = 20.0f;
    o->altitude = 20.0f;
    auto of = orbit_cli->async_send_request(o);
    ASSERT_TRUE(wait(of));
    auto orr = of.get();
    EXPECT_FALSE(orr->success);
    EXPECT_NE(orr->message.find("PX4 Home not valid"), std::string::npos) << orr->message;

    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION).empty());
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT).empty());
}

TEST_F(HomeControllerTest, GotoAndOrbitUseHomeAltitudeAndGetStateCarriesHome) {
    ASSERT_TRUE(spin([&]() {
        home_pub->publish(make_home());
        publish_airborne();
        return probe->get_home().valid;
    }));

    auto g = std::make_shared<drone_interfaces::srv::GotoLocation::Request>();
    g->frame = drone_interfaces::srv::GotoLocation::Request::FRAME_GLOBAL;
    g->latitude = 47.3980;
    g->longitude = 8.5456;
    g->altitude = 20.0f;
    auto gf = goto_cli->async_send_request(g);
    ASSERT_TRUE(spin([&]() {
        home_pub->publish(make_home());
        return !commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION).empty();
    }));
    EXPECT_FLOAT_EQ(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION)[0].param7, 508.25f);
    ASSERT_TRUE(wait(gf, 3000ms));   // the fake PX4 never takes the target; only the altitude matters here

    auto o = std::make_shared<drone_interfaces::srv::Orbit::Request>();
    o->frame = drone_interfaces::srv::Orbit::Request::FRAME_GLOBAL;
    o->latitude = 47.3980;
    o->longitude = 8.5456;
    o->radius = 20.0f;
    o->altitude = 30.0f;
    auto of = orbit_cli->async_send_request(o);
    ASSERT_TRUE(wait(of));
    EXPECT_TRUE(of.get()->success) << of.get()->message;
    ASSERT_EQ(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT).size(), 1u);
    EXPECT_FLOAT_EQ(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT)[0].param7, 518.25f);

    auto sf = state_cli->async_send_request(std::make_shared<drone_interfaces::srv::GetState::Request>());
    ASSERT_TRUE(wait(sf));
    auto st = sf.get();
    EXPECT_TRUE(st->home_valid);
    EXPECT_DOUBLE_EQ(st->home_lat, 47.3977419);
    EXPECT_DOUBLE_EQ(st->home_lon, 8.5455938);
    EXPECT_FLOAT_EQ(st->home_alt_amsl, 488.25f);
    EXPECT_FLOAT_EQ(st->home_x, 20.0f);
    EXPECT_FLOAT_EQ(st->home_y, -1.5f);
    EXPECT_FLOAT_EQ(st->home_z, -0.75f);
    EXPECT_EQ(st->home_update_count, 3u);
    EXPECT_FLOAT_EQ(st->height_above_home, 14.25f);   // -0.75 - (-15)

    // GetState while Home is invalid: home_valid false, height_above_home NaN
    auto m = make_home();
    m.valid_hpos = false;
    home_pub->publish(m);
    ASSERT_TRUE(spin([&]() { return !probe->get_home().valid; }));
    spin([&]() { return false; }, 100ms);
    sf = state_cli->async_send_request(std::make_shared<drone_interfaces::srv::GetState::Request>());
    ASSERT_TRUE(wait(sf));
    st = sf.get();
    EXPECT_FALSE(st->home_valid);
    EXPECT_TRUE(std::isnan(st->height_above_home));
}

// After touchdown (PX4 land detector: landed, still armed until auto-disarm) and while the landed state is unknown,
// goto/orbit/takeoff_to are refused with the reason and send nothing to PX4.
TEST_F(HomeControllerTest, GotoOrbitTakeoffRefusedAfterTouchdownAndWhenLandedStateUnknown) {
    home_pub->publish(make_home());
    ASSERT_TRUE(spin([&]() { publish_airborne(); return probe->get_home().valid; }));
    auto takeoff_cli = px4->create_client<drone_interfaces::srv::Takeoff>("/t_hctl/takeoff_to");
    ASSERT_TRUE(spin([&]() { return takeoff_cli->service_is_ready(); }));
    auto g = std::make_shared<drone_interfaces::srv::GotoLocation::Request>();
    g->frame = drone_interfaces::srv::GotoLocation::Request::FRAME_GLOBAL;
    g->latitude = 47.3980;
    g->longitude = 8.5456;
    auto o = std::make_shared<drone_interfaces::srv::Orbit::Request>();
    o->frame = drone_interfaces::srv::Orbit::Request::FRAME_GLOBAL;
    o->latitude = 47.3980;
    o->longitude = 8.5456;
    o->radius = 20.0f;
    auto t = std::make_shared<drone_interfaces::srv::Takeoff::Request>();
    t->altitude = 10.0f;

    // In the air: takeoff_to is refused (armed), with the landed state in the reason.
    auto tf = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(tf));
    auto tr = tf.get();
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("armed (AIRBORNE)"), std::string::npos) << tr->message;

    // 1. Touchdown: armed, takeoff_time set, land detector says landed.
    sim_in_air = false;
    ASSERT_TRUE(spin([&]() { publish_airborne(); return probe->get_landing_state() == LandingState::LANDED; }));
    auto gf = goto_cli->async_send_request(g);
    ASSERT_TRUE(wait(gf));
    auto gr = gf.get();
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("vehicle has landed"), std::string::npos) << gr->message;
    auto of = orbit_cli->async_send_request(o);
    ASSERT_TRUE(wait(of));
    auto orr = of.get();
    EXPECT_FALSE(orr->success);
    EXPECT_NE(orr->message.find("vehicle has landed"), std::string::npos) << orr->message;
    tf = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(tf));
    tr = tf.get();
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("armed (LANDED)"), std::string::npos) << tr->message;

    // 2. Land detector input lost while armed: UNKNOWN; refused with "unknown".
    sim_in_air = true;
    sim_flags = false;
    ASSERT_TRUE(spin([&]() { publish_airborne(); return probe->get_landing_state() == LandingState::UNKNOWN; },
                     4000ms));
    gf = goto_cli->async_send_request(g);
    ASSERT_TRUE(wait(gf));
    gr = gf.get();
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("PX4 landed state unknown"), std::string::npos) << gr->message;
    of = orbit_cli->async_send_request(o);
    ASSERT_TRUE(wait(of));
    orr = of.get();
    EXPECT_FALSE(orr->success);
    EXPECT_NE(orr->message.find("PX4 landed state unknown"), std::string::npos) << orr->message;

    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION).empty());
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT).empty());
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF).empty());
}

// PX4's live limits (companion probe px4_params) refuse out-of-range requests with the reason; nothing is clamped.
TEST_F(HomeControllerTest, RequestsOutsidePx4LimitsAreRefusedNotClamped) {
    auto companion = px4->create_publisher<std_msgs::msg::String>(
        "/t_hctl/px4_companion_status", rclcpp::QoS(1).reliable().transient_local());
    std_msgs::msg::String cs;
    cs.data = "{\"px4_link_ok\":true,\"px4_params\":{\"GF_MAX_VER_DIST\":50,\"GF_MAX_HOR_DIST\":100,"
              "\"MPC_XY_CRUISE\":5,\"MPC_XY_VEL_MAX\":8}}";
    companion->publish(cs);
    ASSERT_TRUE(spin([&]() {
        home_pub->publish(make_home());
        publish_airborne();
        double v = 0.0;
        return probe->get_home().valid && ctrl->px4_param("GF_MAX_VER_DIST", v) && v == 50.0;
    }));
    auto call_goto = [&](float alt, float speed) {
        auto g = std::make_shared<drone_interfaces::srv::GotoLocation::Request>();
        g->frame = drone_interfaces::srv::GotoLocation::Request::FRAME_GLOBAL;
        g->latitude = 47.3980;
        g->longitude = 8.5456;
        g->altitude = alt;
        g->speed = speed;
        auto f = goto_cli->async_send_request(g);
        EXPECT_TRUE(wait(f, 3000ms));
        return f.get();
    };
    auto gr = call_goto(60.0f, 0.0f);
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("above PX4's GF_MAX_VER_DIST (50 m)"), std::string::npos) << gr->message;
    gr = call_goto(130.0f, 0.0f);
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("DroneOS's 120 m height limit"), std::string::npos) << gr->message;
    gr = call_goto(20.0f, 0.5f);
    EXPECT_FALSE(gr->success);
    EXPECT_NE(gr->message.find("speed 0.5 m/s is below 1 m/s"), std::string::npos) << gr->message;
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_REPOSITION).empty());

    // Orbit centre ~29 m from Home: radius 80 reaches ~109 m > GF_MAX_HOR_DIST 100; radius 20 fits.
    auto call_orbit = [&](float radius) {
        auto o = std::make_shared<drone_interfaces::srv::Orbit::Request>();
        o->frame = drone_interfaces::srv::Orbit::Request::FRAME_GLOBAL;
        o->latitude = 47.3980;
        o->longitude = 8.5456;
        o->radius = radius;
        auto f = orbit_cli->async_send_request(o);
        EXPECT_TRUE(wait(f));
        return f.get();
    };
    auto orr = call_orbit(80.0f);
    EXPECT_FALSE(orr->success);
    EXPECT_NE(orr->message.find("beyond PX4's GF_MAX_HOR_DIST (100 m)"), std::string::npos) << orr->message;
    orr = call_orbit(500.0f);
    EXPECT_FALSE(orr->success);
    EXPECT_NE(orr->message.find("outside DroneOS's 2-300 m orbit range"), std::string::npos) << orr->message;
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT).empty());
    orr = call_orbit(20.0f);
    EXPECT_TRUE(orr->success) << orr->message;
    ASSERT_EQ(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT).size(), 1u);
    EXPECT_FLOAT_EQ(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_ORBIT)[0].param1, -20.0f);

    // takeoff_to from the ground: above GF_MAX_VER_DIST or below the minimum is refused before anything is sent.
    sim_armed = false;
    ASSERT_TRUE(spin([&]() { publish_airborne(); return ctrl->get_arming_state() == ArmingState::DISARMED; }));
    auto takeoff_cli = px4->create_client<drone_interfaces::srv::Takeoff>("/t_hctl/takeoff_to");
    ASSERT_TRUE(spin([&]() { return takeoff_cli->service_is_ready(); }));
    auto call_takeoff = [&](float alt) {
        auto t = std::make_shared<drone_interfaces::srv::Takeoff::Request>();
        t->altitude = alt;
        auto f = takeoff_cli->async_send_request(t);
        EXPECT_TRUE(wait(f));
        return f.get();
    };
    auto tr = call_takeoff(60.0f);
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("60.0 m above Home is above PX4's GF_MAX_VER_DIST (50 m)"), std::string::npos)
        << tr->message;
    tr = call_takeoff(1.0f);
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("below the 2 m minimum takeoff height"), std::string::npos) << tr->message;
    tr = call_takeoff(40.0f);   // within the limits: gets past them (then PX4's preflight check refuses here)
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("can_arm=false"), std::string::npos) << tr->message;
    EXPECT_TRUE(commands(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF).empty());
}

// GF_MAX_VER_DIST not reported: only DroneOS's own 120 m bound applies.
TEST_F(HomeControllerTest, UnknownPx4CeilingLeavesOnlyTheDroneOsBound) {
    sim_armed = false;
    ASSERT_TRUE(spin([&]() { publish_airborne(); return ctrl->get_arming_state() == ArmingState::DISARMED; }));
    double v = 0.0;
    EXPECT_FALSE(ctrl->px4_param("GF_MAX_VER_DIST", v));
    auto takeoff_cli = px4->create_client<drone_interfaces::srv::Takeoff>("/t_hctl/takeoff_to");
    ASSERT_TRUE(spin([&]() { return takeoff_cli->service_is_ready(); }));
    auto t = std::make_shared<drone_interfaces::srv::Takeoff::Request>();
    t->altitude = 60.0f;
    auto f = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(f));
    EXPECT_NE(f.get()->message.find("can_arm=false"), std::string::npos) << f.get()->message;
    t->altitude = 130.0f;
    f = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(f));
    EXPECT_NE(f.get()->message.find("DroneOS's 120 m height limit"), std::string::npos) << f.get()->message;
}

// A "land" sent on the ground left PX4 in Land, where it won't arm: takeoff_to and arm select Hold first and go on
// once PX4 shows it; a "land" while disarmed on the ground is refused, so the API can't park it there.
TEST_F(HomeControllerTest, TakeoffAndArmLeaveLandModeFirstAndGroundLandIsRefused) {
    using VC = px4_msgs::msg::VehicleCommand;
    using VS = px4_msgs::msg::VehicleStatus;
    home_pub->publish(make_home());
    emulate_modes = true;
    sim_armed = false;
    sim_in_air = false;
    sim_nav = VS::NAVIGATION_STATE_AUTO_LAND;
    ASSERT_TRUE(spin([&]() {
        publish_airborne();
        return ctrl->get_arming_state() == ArmingState::DISARMED && probe->get_raw_nav_state() == sim_nav &&
               probe->get_landing_state() == LandingState::LANDED && probe->get_home().valid;
    }));
    auto land_cli = px4->create_client<std_srvs::srv::Trigger>("/t_hctl/land");
    auto arm_cli = px4->create_client<std_srvs::srv::Trigger>("/t_hctl/arm");
    auto takeoff_cli = px4->create_client<drone_interfaces::srv::Takeoff>("/t_hctl/takeoff_to");
    ASSERT_TRUE(spin([&]() {
        return land_cli->service_is_ready() && arm_cli->service_is_ready() && takeoff_cli->service_is_ready();
    }));
    auto index_of = [&](uint32_t id) {
        std::lock_guard<std::mutex> lock(mu);
        for (size_t i = 0; i < cmds.size(); ++i) if (cmds[i].command == id) return static_cast<int>(i);
        return -1;
    };

    // 1. land while disarmed on the ground: refused with the reason, nothing sent.
    auto lf = land_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(wait(lf));
    const auto lr = lf.get();
    EXPECT_FALSE(lr->success);
    EXPECT_NE(lr->message.find("disarmed on the ground"), std::string::npos) << lr->message;
    EXPECT_TRUE(commands(VC::VEHICLE_CMD_NAV_LAND).empty());

    // 2. takeoff_to from Land: Hold, then Takeoff, then arm; PX4 arms.
    auto t = std::make_shared<drone_interfaces::srv::Takeoff::Request>();
    t->altitude = 10.0f;
    auto tf = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(tf, 5000ms));
    auto tr = tf.get();
    EXPECT_TRUE(tr->success) << tr->message;
    const int hold = index_of(VC::VEHICLE_CMD_DO_SET_MODE), takeoff = index_of(VC::VEHICLE_CMD_NAV_TAKEOFF),
              arm = index_of(VC::VEHICLE_CMD_COMPONENT_ARM_DISARM);
    ASSERT_GE(hold, 0);
    EXPECT_FLOAT_EQ(commands(VC::VEHICLE_CMD_DO_SET_MODE)[0].param2, 4.0f);
    EXPECT_FLOAT_EQ(commands(VC::VEHICLE_CMD_DO_SET_MODE)[0].param3, 3.0f);
    EXPECT_LT(hold, takeoff);
    EXPECT_LT(takeoff, arm);
    EXPECT_TRUE(sim_armed);

    // 3. arm from Land: Hold first, then arm.
    {
        std::lock_guard<std::mutex> lock(mu);
        cmds.clear();
    }
    sim_armed = false;
    sim_nav = VS::NAVIGATION_STATE_AUTO_LAND;
    ASSERT_TRUE(spin([&]() {
        publish_airborne();
        return ctrl->get_arming_state() == ArmingState::DISARMED && probe->get_raw_nav_state() == sim_nav;
    }));
    auto af = arm_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(wait(af, 5000ms));
    const auto ar = af.get();
    EXPECT_TRUE(ar->success) << ar->message;
    EXPECT_EQ(index_of(VC::VEHICLE_CMD_DO_SET_MODE), 0);
    EXPECT_EQ(index_of(VC::VEHICLE_CMD_COMPONENT_ARM_DISARM), 1);

    // 4. PX4 accepts Hold but stays in Land: takeoff_to is refused with the mode, and nothing is armed.
    {
        std::lock_guard<std::mutex> lock(mu);
        cmds.clear();
    }
    sim_armed = false;
    sim_nav = VS::NAVIGATION_STATE_AUTO_LAND;
    hold_ignored = true;
    ASSERT_TRUE(spin([&]() {
        publish_airborne();
        return ctrl->get_arming_state() == ArmingState::DISARMED && probe->get_raw_nav_state() == sim_nav;
    }));
    tf = takeoff_cli->async_send_request(t);
    ASSERT_TRUE(wait(tf, 5000ms));
    tr = tf.get();
    EXPECT_FALSE(tr->success);
    EXPECT_NE(tr->message.find("2 s after accepting Hold"), std::string::npos) << tr->message;
    EXPECT_TRUE(commands(VC::VEHICLE_CMD_NAV_TAKEOFF).empty());
    EXPECT_TRUE(commands(VC::VEHICLE_CMD_COMPONENT_ARM_DISARM).empty());
}

TEST(Px4ModePreventsArming, MatchesPx4ModeRequirements) {
    using VS = px4_msgs::msg::VehicleStatus;
    for (uint8_t n : {VS::NAVIGATION_STATE_AUTO_RTL, VS::NAVIGATION_STATE_DESCEND, VS::NAVIGATION_STATE_TERMINATION,
                      VS::NAVIGATION_STATE_AUTO_LAND, VS::NAVIGATION_STATE_AUTO_FOLLOW_TARGET,
                      VS::NAVIGATION_STATE_AUTO_PRECLAND, VS::NAVIGATION_STATE_ORBIT}) {
        EXPECT_TRUE(drone_core::safety::px4_mode_prevents_arming(n)) << int(n);
    }
    for (uint8_t n : {VS::NAVIGATION_STATE_MANUAL, VS::NAVIGATION_STATE_POSCTL, VS::NAVIGATION_STATE_AUTO_MISSION,
                      VS::NAVIGATION_STATE_AUTO_LOITER, VS::NAVIGATION_STATE_OFFBOARD,
                      VS::NAVIGATION_STATE_AUTO_TAKEOFF, VS::NAVIGATION_STATE_EXTERNAL1}) {
        EXPECT_FALSE(drone_core::safety::px4_mode_prevents_arming(n)) << int(n);
    }
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int rc = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return rc;
}
