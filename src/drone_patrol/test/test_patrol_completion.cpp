// PATROL's end-of-mission handover on px4-ros2-interface-lib release/1.18, against a fake FMU that answers like PX4
// v1.18: registration, setpoint type check (SetpointConfig), executor commands (acked at once) and ModeCompleted
// relayed from fmu/in to fmu/out. The last leg completes with Success, the executor schedules RTL, and PX4's
// vehicle_status keeps saying PATROL for a while: the mode's 30 Hz timer keeps ticking with the mission already
// finished. Those trailing ticks must not report a failure (no FAILURE_OTHER, no failed mission). release/1.18
// completed() publishes on every call (lib mode.cpp:326-340), so repeats of the first result are expected.
#include <px4_ros2/utils/message_version.hpp>
#include <gtest/gtest.h>

#define main patrol_node_main_unused
#include "../src/patrol_node.cpp"
#undef main

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <px4_msgs/msg/message_format_request.hpp>
#include <px4_msgs/msg/message_format_response.hpp>
#include <px4_msgs/msg/mode_completed.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/register_ext_component_request.hpp>
#include <px4_msgs/msg/setpoint_config.hpp>
#include <px4_msgs/msg/setpoint_config_reply.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

#include <atomic>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <thread>
#include <vector>

namespace
{
constexpr uint8_t kPatrolNavState = 23;
constexpr uint8_t kExecutorId = 1;
const char * kPrefix = "/patrol_completion_test/";

// PX4's message format hash (lib release/1.18 src/components/message_compatibility_check.cpp:36-102): FNV-1a over the
// field list of the .msg file, nested types expanded.
std::string fieldsStr(const std::string & type, const std::string & dir)
{
  std::ifstream file(dir + "/msg/" + type + ".msg");
  const std::string text{std::istreambuf_iterator<char>(file), {}};
  static const std::regex re{R"((?:^|\n)\s*([a-zA-Z0-9_/]+)(\[[^\]]*\])?\s+(\w+)[ \t]*(=)?)"};
  static const std::set<std::string> basic{"bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16",
    "uint16", "int32", "uint32", "int64", "uint64", "string", "wstring"};
  std::string out;
  for (std::sregex_iterator it(text.begin(), text.end(), re); it != std::sregex_iterator(); ++it) {
    if ((*it)[4] == "=") {continue;}
    out += std::string((*it)[1]) + std::string((*it)[2]) + ' ' + std::string((*it)[3]) + '\n';
    if (!basic.count((*it)[1])) {out += fieldsStr((*it)[1], dir);}
  }
  return out;
}

uint32_t messageHash(const std::string & type)
{
  static const std::string dir = ament_index_cpp::get_package_share_directory("px4_msgs");
  uint32_t h = 0x811c9dc5;
  for (unsigned char c : fieldsStr(type, dir)) {h = (h ^ c) * 0x1000193;}
  return h;
}

std::string typeForTopic(const std::string & topic)
{
  static const std::map<std::string, std::string> overrides{
    {"fmu/in/config_overrides_request", "ConfigOverrides"}, {"fmu/out/config_overrides_confirm", "ConfigOverrides"}, {"fmu/in/vehicle_command_mode_executor", "VehicleCommand"},
    {"fmu/in/vehicle_visual_odometry", "VehicleOdometry"}};
  const auto o = overrides.find(topic);
  if (o != overrides.end()) {return o->second;}
  std::string s = topic.substr(topic.find_last_of('/') + 1), camel;
  bool up = true;
  for (char c : s) {
    if (c == '_') {up = true; continue;}
    camel += up ? static_cast<char>(std::toupper(c)) : c;
    up = false;
  }
  return camel;
}

// Answers like PX4 on its own thread (the lib blocks the node's thread in registration and in command acks), in its
// own ROS context (its own DDS participant, like the real agent).
rclcpp::Context::SharedPtr fmuContext()
{
  auto ctx = std::make_shared<rclcpp::Context>();
  ctx->init(0, nullptr);
  return ctx;
}

rclcpp::ExecutorOptions executorOptions(const rclcpp::Context::SharedPtr & ctx)
{
  rclcpp::ExecutorOptions o;
  o.context = ctx;
  return o;
}

class FakeFmu
{
public:
  FakeFmu()
  : _ctx(fmuContext()),
    _node(std::make_shared<rclcpp::Node>("fake_fmu", rclcpp::NodeOptions().context(_ctx))), _p(kPrefix),
    _exec(executorOptions(_ctx))
  {
    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _status_pub = _node->create_publisher<px4_msgs::msg::VehicleStatus>(_p + "fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(), px4_qos);
    _lpos_pub = _node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      _p + "fmu/out/vehicle_local_position" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLocalPosition>(), px4_qos);
    _flags_pub = _node->create_publisher<px4_msgs::msg::VehicleLandDetected>(
      _p + "fmu/out/vehicle_land_detected" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLandDetected>(), px4_qos);
    _reply_pub = _node->create_publisher<px4_msgs::msg::RegisterExtComponentReply>(
      _p + "fmu/out/register_ext_component_reply" + px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentReply>(), px4_qos);
    _format_pub = _node->create_publisher<px4_msgs::msg::MessageFormatResponse>(
      _p + "fmu/out/message_format_response" + px4_ros2::getMessageNameVersion<px4_msgs::msg::MessageFormatResponse>(), px4_qos);
    _ack_pub = _node->create_publisher<px4_msgs::msg::VehicleCommandAck>(_p + "fmu/out/vehicle_command_ack" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommandAck>(), px4_qos);
    _completed_out_pub = _node->create_publisher<px4_msgs::msg::ModeCompleted>(
      _p + "fmu/out/mode_completed" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ModeCompleted>(), px4_qos);
    _sp_reply_pub = _node->create_publisher<px4_msgs::msg::SetpointConfigReply>(
      _p + "fmu/out/setpoint_config_reply" + px4_ros2::getMessageNameVersion<px4_msgs::msg::SetpointConfigReply>(),
      px4_qos);
    _sp_sub = _node->create_subscription<px4_msgs::msg::SetpointConfig>(
      _p + "fmu/in/setpoint_config" + px4_ros2::getMessageNameVersion<px4_msgs::msg::SetpointConfig>(), 10,
      [this](px4_msgs::msg::SetpointConfig::SharedPtr c) {
        px4_msgs::msg::SetpointConfigReply r{};
        r.type = c->type;
        r.source_id = c->source_id;
        r.result = px4_msgs::msg::SetpointConfigReply::RESULT_SUCCESS;
        r.mode_req_local_position = true;
        _sp_reply_pub->publish(r);
      });

    _request_sub = _node->create_subscription<px4_msgs::msg::RegisterExtComponentRequest>(
      _p + "fmu/in/register_ext_component_request" + px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentRequest>(), 10,
      [this](px4_msgs::msg::RegisterExtComponentRequest::SharedPtr req) {
        px4_msgs::msg::RegisterExtComponentReply r{};
        r.name = req->name;
        r.request_id = req->request_id;
        r.px4_ros2_api_version = req->px4_ros2_api_version;
        r.success = true;
        r.arming_check_id = 1;
        r.mode_id = kPatrolNavState;
        r.mode_executor_id = kExecutorId;
        _reply_pub->publish(r);
      });
    _format_sub = _node->create_subscription<px4_msgs::msg::MessageFormatRequest>(
      _p + "fmu/in/message_format_request" + px4_ros2::getMessageNameVersion<px4_msgs::msg::MessageFormatRequest>(), 10,
      [this](px4_msgs::msg::MessageFormatRequest::SharedPtr req) {
        px4_msgs::msg::MessageFormatResponse r{};
        r.protocol_version = req->protocol_version;
        r.topic_name = req->topic_name;
        r.success = true;
        r.message_hash = messageHash(typeForTopic(reinterpret_cast<const char *>(req->topic_name.data())));
        _format_pub->publish(r);
      });
    _command_sub = _node->create_subscription<px4_msgs::msg::VehicleCommand>(
      _p + "fmu/in/vehicle_command_mode_executor" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommand>(), 10,
      [this](px4_msgs::msg::VehicleCommand::SharedPtr cmd) {
        px4_msgs::msg::VehicleCommandAck ack{};
        ack.command = cmd->command;
        ack.target_component = cmd->source_component;
        ack.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        _ack_pub->publish(ack);
        if (cmd->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE) {
          const auto nav = static_cast<uint8_t>(cmd->param1);
          std::lock_guard<std::mutex> lk(_mtx);
          if (nav != _nav_state) {
            // PX4 switches a few status periods later; until then vehicle_status still says PATROL.
            _pending_nav = nav;
            _switch_at = std::chrono::steady_clock::now() + kSwitchDelay;
          }
        }
      });
    _completed_in_sub = _node->create_subscription<px4_msgs::msg::ModeCompleted>(
      _p + "fmu/in/mode_completed" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ModeCompleted>(), 10,
      [this](px4_msgs::msg::ModeCompleted::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> lk(_mtx);
          _completed.push_back(*msg);
        }
        _completed_out_pub->publish(*msg);   // PX4 hands it to the executor in charge
      });
    _timer = _node->create_wall_timer(50ms, [this]() {publish();});   // PX4 publishes status at >= 2 Hz
    _exec.add_node(_node);
    _thread = std::thread([this]() {
        while (!_stop) {_exec.spin_some(); std::this_thread::sleep_for(1ms);}
      });
  }

  ~FakeFmu()
  {
    _stop = true;
    _thread.join();
    _exec.remove_node(_node);
    _ctx->shutdown("test done");
  }

  void set(bool armed, uint8_t nav_state, uint8_t executor)
  {
    std::lock_guard<std::mutex> lk(_mtx);
    _armed = armed;
    _nav_state = nav_state;
    _executor = executor;
  }
  uint8_t navState()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _nav_state;
  }
  bool subscribersReady() const
  {
    return _status_pub->get_subscription_count() > 0 &&
           _lpos_pub->get_subscription_count() > 0 &&
           _flags_pub->get_subscription_count() > 0;
  }
  uint64_t pubCount() const {return _pub_count.load();}
  std::vector<px4_msgs::msg::ModeCompleted> completed()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _completed;
  }

  static constexpr auto kSwitchDelay = 400ms;

private:
  rclcpp::Context::SharedPtr _ctx;
  rclcpp::Node::SharedPtr _node;
  std::string _p;
  rclcpp::executors::SingleThreadedExecutor _exec;

  void publish()
  {
    px4_msgs::msg::VehicleStatus s{};
    {
      std::lock_guard<std::mutex> lk(_mtx);
      if (_pending_nav && std::chrono::steady_clock::now() >= _switch_at) {
        _nav_state = *_pending_nav;
        _pending_nav.reset();
      }
      s.arming_state = _armed ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED :
        px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
      s.nav_state = _nav_state;
      s.executor_in_charge = _executor;
    }
    _status_pub->publish(s);
    px4_msgs::msg::VehicleLocalPosition lp{};
    lp.xy_valid = lp.z_valid = true;
    lp.x = 10.f;
    lp.y = 0.f;
    lp.z = -20.f;
    _lpos_pub->publish(lp);
    px4_msgs::msg::VehicleLandDetected f{};
    f.landed = false;
    _flags_pub->publish(f);
    _pub_count.fetch_add(1);
  }

  std::thread _thread;
  std::atomic<bool> _stop{false};
  std::atomic<uint64_t> _pub_count{0};
  std::mutex _mtx;
  bool _armed{false};
  uint8_t _nav_state{px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER}, _executor{0};
  std::optional<uint8_t> _pending_nav;
  std::chrono::steady_clock::time_point _switch_at;
  std::vector<px4_msgs::msg::ModeCompleted> _completed;
  rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr _status_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _lpos_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr _flags_pub;
  rclcpp::Publisher<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr _reply_pub;
  rclcpp::Publisher<px4_msgs::msg::MessageFormatResponse>::SharedPtr _format_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommandAck>::SharedPtr _ack_pub;
  rclcpp::Publisher<px4_msgs::msg::ModeCompleted>::SharedPtr _completed_out_pub;
  rclcpp::Publisher<px4_msgs::msg::SetpointConfigReply>::SharedPtr _sp_reply_pub;
  rclcpp::Subscription<px4_msgs::msg::SetpointConfig>::SharedPtr _sp_sub;
  rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentRequest>::SharedPtr _request_sub;
  rclcpp::Subscription<px4_msgs::msg::MessageFormatRequest>::SharedPtr _format_sub;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr _command_sub;
  rclcpp::Subscription<px4_msgs::msg::ModeCompleted>::SharedPtr _completed_in_sub;
  rclcpp::TimerBase::SharedPtr _timer;
};

// The real PatrolMode; counts the setpoint ticks that run after the executor marked the mission finished.
class CountingPatrolMode : public PatrolMode
{
public:
  using PatrolMode::PatrolMode;
  void updateSetpoint(float dt_s) override
  {
    if (_progress && _progress->finished) {++trailing_ticks;}
    PatrolMode::updateSetpoint(dt_s);
  }
  Progress * _progress{nullptr};
  int trailing_ticks{0};
};

template<typename Pred>
bool spinUntil(rclcpp::executors::SingleThreadedExecutor & exec, Pred pred, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    exec.spin_some(10ms);
    if (pred()) {return true;}
  }
  return false;
}
}  // namespace

TEST(PatrolCompletion, TrailingTicksAfterFinishReportNoFailure)
{
  FakeFmu fmu;
  auto node = std::make_shared<rclcpp::Node>("patrol_completion_test", "patrol_completion_test");
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  Progress p;
  CountingPatrolMode mode(*node, p, kPrefix);
  mode._progress = &p;
  PatrolExecutor executor(*node, mode, p, kPrefix);
  ASSERT_TRUE(executor.doRegister());
  ASSERT_EQ(mode.id(), kPatrolNavState);

  // One waypoint where the vehicle already is (reached on the first tick, no hold), then RTL.
  PatrolPlan plan;
  plan.mission_id = 7;
  plan.plan_seq = 1;
  plan.cruise_speed = 5.f;
  plan.max_vertical_speed = 2.f;
  plan.timeout_multiplier = 2.f;
  plan.takeoff_altitude_amsl = NAN;
  drone_interfaces::msg::PatrolPoint wp;
  wp.command = CMD_WAYPOINT;
  wp.x = 10.f;
  wp.y = 0.f;
  wp.z = -20.f;
  wp.acceptance_radius = 2.f;
  wp.hold_time = 0.f;
  plan.points.push_back(wp);
  drone_interfaces::msg::PatrolPoint rtl;
  rtl.command = CMD_RTL;
  plan.points.push_back(rtl);
  p.plan = plan;
  p.plan_valid = true;

  // Wait for DDS discovery and initial local position / land-detected telemetry before activating PATROL.
  ASSERT_TRUE(spinUntil(exec, [&]() {return fmu.subscribersReady();}, 5s));
  const auto ready_pub = fmu.pubCount();
  ASSERT_TRUE(spinUntil(exec, [&]() {return fmu.pubCount() >= ready_pub + 4;}, 5s));
  spinUntil(exec, [] {return false;}, 100ms);

  // Airborne and armed; PX4 selects PATROL with the executor in charge.
  fmu.set(true, kPatrolNavState, kExecutorId);

  // Leg done -> Success -> executor finish() -> rtl(); PX4 keeps PATROL in vehicle_status for kSwitchDelay.
  ASSERT_TRUE(spinUntil(exec, [&]() {return p.finished;}, 10s)) << "state " << p.state << " reason " << p.reason;
  EXPECT_EQ(p.state, "RTL");
  ASSERT_TRUE(spinUntil(exec, [&]() {
      return fmu.navState() == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL && !mode.isActive();
    }, 5s));
  // Let anything still in flight arrive.
  spinUntil(exec, [] {return false;}, 300ms);

  // The sequence under test really happened: PATROL ticked with the mission finished, before PX4 switched.
  EXPECT_GE(mode.trailing_ticks, 3);

  const auto completed = fmu.completed();
  ASSERT_FALSE(completed.empty());
  for (const auto & c : completed) {
    EXPECT_NE(c.result, px4_msgs::msg::ModeCompleted::RESULT_FAILURE_OTHER) << "false PATROL failure reported";
  }
  for (const auto & c : completed) {   // the first result, repeated
    EXPECT_EQ(c.nav_state, kPatrolNavState);
    EXPECT_EQ(c.result, px4_msgs::msg::ModeCompleted::RESULT_SUCCESS);
  }
  EXPECT_TRUE(p.finished);
  EXPECT_FALSE(p.failed) << p.reason;
  EXPECT_EQ(p.state, "RTL");
  EXPECT_TRUE(p.reason.empty()) << p.reason;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
