// PATROL's mode requirements, end-of-mission Return/Land handover, and fallback ladder on px4-ros2-interface-lib
// release/1.18, against a fake FMU that answers like PX4 v1.18: registration, arming check requests/replies, setpoint
// type check (SetpointConfig), executor commands (accepted or rejected per mode), and ModeCompleted relayed from
// fmu/in to fmu/out.
#include <px4_ros2/utils/message_version.hpp>
#include <gtest/gtest.h>

#define main patrol_node_main_unused
#include "../src/patrol_node.cpp"
#undef main

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <px4_msgs/msg/arming_check_reply.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/goto_setpoint.hpp>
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
constexpr uint8_t kLzCheckNavState = 24;
constexpr uint8_t kExecutorId = 1;

std::string nextPrefix()
{
  static std::atomic<int> seq{0};
  return "/patrol_completion_test_" + std::to_string(++seq) + "/";
}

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
    {"fmu/in/config_overrides_request", "ConfigOverrides"},
    {"fmu/out/config_overrides_confirm", "ConfigOverrides"},
    {"fmu/in/vehicle_command_mode_executor", "VehicleCommand"},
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
  explicit FakeFmu(const std::string & prefix)
  : _ctx(fmuContext()),
    _node(std::make_shared<rclcpp::Node>("fake_fmu", rclcpp::NodeOptions().context(_ctx))), _p(prefix),
    _exec(executorOptions(_ctx))
  {
    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _status_pub = _node->create_publisher<px4_msgs::msg::VehicleStatus>(
      _p + "fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(), px4_qos);
    _lpos_pub = _node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      _p + "fmu/out/vehicle_local_position" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLocalPosition>(),
      px4_qos);
    _flags_pub = _node->create_publisher<px4_msgs::msg::VehicleLandDetected>(
      _p + "fmu/out/vehicle_land_detected" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLandDetected>(),
      px4_qos);
    _reply_pub = _node->create_publisher<px4_msgs::msg::RegisterExtComponentReply>(
      _p + "fmu/out/register_ext_component_reply" +
      px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentReply>(), px4_qos);
    _arming_req_pub = _node->create_publisher<px4_msgs::msg::ArmingCheckRequest>(
      _p + "fmu/out/arming_check_request" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ArmingCheckRequest>(),
      px4_qos);
    _format_pub = _node->create_publisher<px4_msgs::msg::MessageFormatResponse>(
      _p + "fmu/out/message_format_response" + px4_ros2::getMessageNameVersion<px4_msgs::msg::MessageFormatResponse>(),
      px4_qos);
    _ack_pub = _node->create_publisher<px4_msgs::msg::VehicleCommandAck>(
      _p + "fmu/out/vehicle_command_ack" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommandAck>(),
      px4_qos);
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
      _p + "fmu/in/register_ext_component_request" +
      px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentRequest>(), 10,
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
    _arming_reply_sub = _node->create_subscription<px4_msgs::msg::ArmingCheckReply>(
      _p + "fmu/in/arming_check_reply" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ArmingCheckReply>(), 10,
      [this](px4_msgs::msg::ArmingCheckReply::SharedPtr reply) {
        std::lock_guard<std::mutex> lk(_mtx);
        _arming_replies.push_back(*reply);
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
      _p + "fmu/in/vehicle_command_mode_executor" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommand>(),
      10,
      [this](px4_msgs::msg::VehicleCommand::SharedPtr cmd) {
        px4_msgs::msg::VehicleCommandAck ack{};
        ack.command = cmd->command;
        ack.target_component = cmd->source_component;
        ack.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED;
        if (cmd->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE) {
          const auto nav = static_cast<uint8_t>(cmd->param1);
          std::lock_guard<std::mutex> lk(_mtx);
          _requested_nav_states.push_back(nav);
          if (_rejected_nav_states.count(nav) > 0) {
            ack.result = px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_DENIED;
          } else if (nav != _nav_state) {
            // PX4 switches a few status periods later; until then vehicle_status still says PATROL.
            _pending_nav = nav;
            _switch_at = std::chrono::steady_clock::now() + kSwitchDelay;
          }
        }
        _ack_pub->publish(ack);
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
    _goto_sub = _node->create_subscription<px4_msgs::msg::GotoSetpoint>(
      _p + "fmu/in/goto_setpoint" + px4_ros2::getMessageNameVersion<px4_msgs::msg::GotoSetpoint>(), 10,
      [this](px4_msgs::msg::GotoSetpoint::SharedPtr sp) {
        std::lock_guard<std::mutex> lk(_mtx);
        _goto_setpoints.push_back(*sp);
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

  void set(bool armed, uint8_t nav_state, uint8_t executor, bool failsafe = false)
  {
    std::lock_guard<std::mutex> lk(_mtx);
    _armed = armed;
    _nav_state = nav_state;
    _executor = executor;
    _failsafe = failsafe;
    _pending_nav.reset();
  }
  void rejectNavState(uint8_t nav_state)
  {
    std::lock_guard<std::mutex> lk(_mtx);
    _rejected_nav_states.insert(nav_state);
  }
  void setLocalPositionValid(bool valid)
  {
    std::lock_guard<std::mutex> lk(_mtx);
    _lpos_valid = valid;
  }
  void publishModeCompleted(uint8_t nav_state, uint8_t result)
  {
    px4_msgs::msg::ModeCompleted m{};
    m.nav_state = nav_state;
    m.result = result;
    _completed_out_pub->publish(m);
  }
  void requestArmingCheck(uint8_t request_id, uint32_t valid_registrations_mask)
  {
    px4_msgs::msg::ArmingCheckRequest req{};
    req.request_id = request_id;
    req.valid_registrations_mask = valid_registrations_mask;
    _arming_req_pub->publish(req);
  }
  uint8_t navState()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _nav_state;
  }
  std::vector<uint8_t> requestedNavStates()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _requested_nav_states;
  }
  std::vector<px4_msgs::msg::ArmingCheckReply> armingReplies()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _arming_replies;
  }
  bool subscribersReady() const
  {
    return _status_pub->get_subscription_count() > 0 &&
           _lpos_pub->get_subscription_count() > 0 &&
           _flags_pub->get_subscription_count() > 0;
  }
  bool armingCheckReady() const
  {
    return _arming_req_pub->get_subscription_count() > 0 &&
           _arming_reply_sub->get_publisher_count() > 0;
  }
  uint64_t pubCount() const {return _pub_count.load();}
  std::vector<px4_msgs::msg::ModeCompleted> completed()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _completed;
  }
  size_t gotoSetpointCount()
  {
    std::lock_guard<std::mutex> lk(_mtx);
    return _goto_setpoints.size();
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
    bool lpos_valid = true;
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
      s.failsafe = _failsafe;
      lpos_valid = _lpos_valid;
    }
    _status_pub->publish(s);
    px4_msgs::msg::VehicleLocalPosition lp{};
    lp.xy_valid = lp.z_valid = lpos_valid;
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
  bool _failsafe{false};
  bool _lpos_valid{true};
  uint8_t _nav_state{px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER}, _executor{0};
  std::optional<uint8_t> _pending_nav;
  std::chrono::steady_clock::time_point _switch_at;
  std::set<uint8_t> _rejected_nav_states;
  std::vector<uint8_t> _requested_nav_states;
  std::vector<px4_msgs::msg::ArmingCheckReply> _arming_replies;
  std::vector<px4_msgs::msg::ModeCompleted> _completed;
  std::vector<px4_msgs::msg::GotoSetpoint> _goto_setpoints;
  rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr _status_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _lpos_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleLandDetected>::SharedPtr _flags_pub;
  rclcpp::Publisher<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr _reply_pub;
  rclcpp::Publisher<px4_msgs::msg::ArmingCheckRequest>::SharedPtr _arming_req_pub;
  rclcpp::Publisher<px4_msgs::msg::MessageFormatResponse>::SharedPtr _format_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommandAck>::SharedPtr _ack_pub;
  rclcpp::Publisher<px4_msgs::msg::ModeCompleted>::SharedPtr _completed_out_pub;
  rclcpp::Publisher<px4_msgs::msg::SetpointConfigReply>::SharedPtr _sp_reply_pub;
  rclcpp::Subscription<px4_msgs::msg::SetpointConfig>::SharedPtr _sp_sub;
  rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentRequest>::SharedPtr _request_sub;
  rclcpp::Subscription<px4_msgs::msg::ArmingCheckReply>::SharedPtr _arming_reply_sub;
  rclcpp::Subscription<px4_msgs::msg::MessageFormatRequest>::SharedPtr _format_sub;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommand>::SharedPtr _command_sub;
  rclcpp::Subscription<px4_msgs::msg::ModeCompleted>::SharedPtr _completed_in_sub;
  rclcpp::Subscription<px4_msgs::msg::GotoSetpoint>::SharedPtr _goto_sub;
  rclcpp::TimerBase::SharedPtr _timer;
};

// The real PatrolMode; counts the setpoint ticks that run after the last patrol leg finished while PX4's
// vehicle_status has not yet switched out of PATROL.
class CountingPatrolMode : public PatrolMode
{
public:
  using PatrolMode::PatrolMode;
  void updateSetpoint(float dt_s) override
  {
    if (_progress && _progress->endItem(_progress->current)) {++trailing_ticks;}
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

PatrolPlan makeTerminalPlan(uint16_t terminal_cmd, float wp_x = 10.f)
{
  PatrolPlan plan;
  plan.mission_id = 7;
  plan.plan_seq = 1;
  plan.cruise_speed = 5.f;
  plan.max_vertical_speed = 2.f;
  plan.timeout_multiplier = 2.f;
  plan.takeoff_altitude_amsl = NAN;
  drone_interfaces::msg::PatrolPoint wp;
  wp.command = CMD_WAYPOINT;
  wp.x = wp_x;
  wp.y = 0.f;
  wp.z = -20.f;
  wp.acceptance_radius = 2.f;
  wp.hold_time = 0.f;
  plan.points.push_back(wp);
  drone_interfaces::msg::PatrolPoint end;
  end.command = terminal_cmd;
  plan.points.push_back(end);
  return plan;
}

struct StatusSnapshot
{
  uint32_t plan_seq{0};
  std::string state;
  bool running{false};
  bool finished{false};
  bool failed{false};
  std::string reason;
  uint16_t current{0};
};

struct PatrolHarness
{
  std::string prefix{nextPrefix()};
  FakeFmu fmu{prefix};
  rclcpp::Node::SharedPtr node{std::make_shared<rclcpp::Node>("patrol_completion_test")};
  rclcpp::executors::SingleThreadedExecutor exec;
  Progress p;
  std::vector<StatusSnapshot> snapshots;
  std::unique_ptr<CountingPatrolMode> mode;
  std::unique_ptr<PatrolExecutor> executor;

  PatrolHarness()
  {
    exec.add_node(node);
    p.changed = [this]() {
        snapshots.push_back({p.plan.plan_seq, p.state, p.running, p.finished, p.failed, p.reason, p.current});
      };
    mode = std::make_unique<CountingPatrolMode>(*node, p, prefix);
    mode->_progress = &p;
    executor = std::make_unique<PatrolExecutor>(*node, *mode, p, prefix);
  }

  void applyPlan(const PatrolPlan & plan)
  {
    executor->resetFinalStep();
    p.applyPlan(plan, executor->isInCharge());
    if (p.changed) {p.changed();}
  }

  bool registerAndWaitReady()
  {
    if (!executor->doRegister() || mode->id() != kPatrolNavState) {return false;}
    if (!spinUntil(exec, [this]() {return fmu.subscribersReady();}, 5s)) {return false;}
    const auto ready_pub = fmu.pubCount();
    if (!spinUntil(exec, [this, ready_pub]() {return fmu.pubCount() >= ready_pub + 4;}, 5s)) {return false;}
    spinUntil(exec, [] {return false;}, 100ms);
    return true;
  }
};
}  // namespace

TEST(PatrolCompletion, TrailingTicksAfterFinishReportNoFailure)
{
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  // One waypoint where the vehicle already is (reached on the first tick, no hold), then RTL.
  h.p.plan = makeTerminalPlan(CMD_RTL);
  h.p.plan_valid = true;

  // Airborne and armed; PX4 selects PATROL with the executor in charge.
  h.fmu.set(true, kPatrolNavState, kExecutorId);

  // Leg done -> Success -> executor finish() -> rtl(); p.finished must NOT be set before RTL finishes/hands over.
  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.state == "RTL";}, 10s))
    << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.failed) << h.p.reason;

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.fmu.navState() == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL && !h.mode->isActive();
    }, 5s));
  spinUntil(h.exec, [] {return false;}, 300ms);

  // PATROL ticked repeatedly after its legs completed while waiting for PX4 to switch out of PATROL.
  EXPECT_GE(h.mode->trailing_ticks, 3);

  const auto completed = h.fmu.completed();
  ASSERT_FALSE(completed.empty());
  for (const auto & c : completed) {
    EXPECT_NE(c.result, px4_msgs::msg::ModeCompleted::RESULT_FAILURE_OTHER) << "false PATROL failure reported";
    EXPECT_EQ(c.nav_state, kPatrolNavState);
    EXPECT_EQ(c.result, px4_msgs::msg::ModeCompleted::RESULT_SUCCESS);
  }

  // Still flying AUTO_RTL: running, not yet finished.
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.failed) << h.p.reason;
  EXPECT_EQ(h.p.state, "RTL");

  // PX4 v1.18 RTL touches down and publishes ModeCompleted::RESULT_SUCCESS, then auto-disarms.
  h.fmu.publishModeCompleted(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL,
                             px4_msgs::msg::ModeCompleted::RESULT_SUCCESS);
  spinUntil(h.exec, [] {return false;}, 150ms);
  EXPECT_FALSE(h.p.finished);   // still armed: waiting for disarm

  h.fmu.set(false, px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL, 0);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.finished;}, 5s))
    << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_FALSE(h.p.running);
  EXPECT_FALSE(h.p.failed) << h.p.reason;
  EXPECT_EQ(h.p.state, "DONE");
  EXPECT_TRUE(h.p.reason.empty()) << h.p.reason;
  ASSERT_FALSE(h.snapshots.empty());
  EXPECT_EQ(h.snapshots.back().state, "DONE");
  EXPECT_TRUE(h.snapshots.back().finished);
}

TEST(PatrolCompletion, PatrolModeAdvertisesGlobalAndHomePositionRequirements)
{
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  EXPECT_TRUE(h.mode->modeRequirements().global_position);
  EXPECT_TRUE(h.mode->modeRequirements().home_position);
  EXPECT_TRUE(h.mode->modeRequirements().local_position);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.fmu.armingCheckReady();}, 5s));
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      h.fmu.requestArmingCheck(42, 1u << 1);
      return !h.fmu.armingReplies().empty();
    }, 5s));

  const auto replies = h.fmu.armingReplies();
  ASSERT_FALSE(replies.empty());
  const auto & reply = replies.back();
  EXPECT_EQ(reply.registration_id, 1u);
  EXPECT_EQ(reply.request_id, 42u);
  EXPECT_TRUE(reply.can_arm_and_run);
  EXPECT_TRUE(reply.mode_req_global_position);
  EXPECT_TRUE(reply.mode_req_home_position);
  EXPECT_TRUE(reply.mode_req_local_position);
}

TEST(PatrolCompletion, FinalRtlRejectedMarksFailedAndFallsBackToLand)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_RTL);
  h.p.plan = makeTerminalPlan(CMD_RTL);
  h.p.plan_valid = true;

  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.failed && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LAND && !h.mode->isActive();
    }, 10s)) << "state " << h.p.state << " reason " << h.p.reason << " nav " << int(h.fmu.navState());

  EXPECT_TRUE(h.p.failed);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.running);
  EXPECT_EQ(h.p.state, "FAILED");
  EXPECT_NE(h.p.reason.find("RTL failed: Rejected"), std::string::npos) << h.p.reason;

  const std::vector<uint8_t> expected{kPatrolNavState, VS::NAVIGATION_STATE_AUTO_RTL, VS::NAVIGATION_STATE_AUTO_LAND};
  EXPECT_EQ(h.fmu.requestedNavStates(), expected);

  for (const auto & c : h.fmu.completed()) {
    EXPECT_EQ(c.result, px4_msgs::msg::ModeCompleted::RESULT_SUCCESS);
  }
  ASSERT_FALSE(h.snapshots.empty());
  EXPECT_TRUE(h.snapshots.back().failed);
  EXPECT_FALSE(h.snapshots.back().finished);
}

TEST(PatrolCompletion, FinalRtlAndLandRejectedFallsBackToDescend)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_RTL);
  h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LAND);
  h.p.plan = makeTerminalPlan(CMD_RTL);
  h.p.plan_valid = true;

  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.failed && h.fmu.navState() == VS::NAVIGATION_STATE_DESCEND && !h.mode->isActive();
    }, 10s)) << "state " << h.p.state << " reason " << h.p.reason << " nav " << int(h.fmu.navState());

  EXPECT_TRUE(h.p.failed);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.running);
  EXPECT_EQ(h.p.state, "FAILED");
  EXPECT_NE(h.p.reason.find("RTL failed: Rejected"), std::string::npos) << h.p.reason;

  const std::vector<uint8_t> expected{
    kPatrolNavState,
    VS::NAVIGATION_STATE_AUTO_RTL,
    VS::NAVIGATION_STATE_AUTO_LAND,
    VS::NAVIGATION_STATE_DESCEND};
  EXPECT_EQ(h.fmu.requestedNavStates(), expected);
}

TEST(PatrolCompletion, FinalLandRejectedMarksFailedAndFallsBackToDescend)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LAND);
  h.p.plan = makeTerminalPlan(CMD_LAND);
  h.p.plan_valid = true;

  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.failed && h.fmu.navState() == VS::NAVIGATION_STATE_DESCEND && !h.mode->isActive();
    }, 10s)) << "state " << h.p.state << " reason " << h.p.reason << " nav " << int(h.fmu.navState());

  EXPECT_TRUE(h.p.failed);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.running);
  EXPECT_EQ(h.p.state, "FAILED");
  EXPECT_NE(h.p.reason.find("LAND failed: Rejected"), std::string::npos) << h.p.reason;

  const std::vector<uint8_t> expected{
    kPatrolNavState,
    VS::NAVIGATION_STATE_AUTO_LAND,
    VS::NAVIGATION_STATE_DESCEND};
  EXPECT_EQ(h.fmu.requestedNavStates(), expected);
}

TEST(PatrolCompletion, FinalLandDeactivationPreservesFailsafeAndModeChange)
{
  using VS = px4_msgs::msg::VehicleStatus;
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());
    h.p.plan = makeTerminalPlan(CMD_LAND);
    h.p.plan_valid = true;
    h.fmu.set(true, kPatrolNavState, kExecutorId);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.state == "LAND" && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LAND;
      }, 10s));
    EXPECT_FALSE(h.p.finished);

    h.fmu.set(true, VS::NAVIGATION_STATE_DESCEND, 0, /*failsafe=*/true);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.state == "DEACTIVATED";}, 5s));
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.failed);
    EXPECT_FALSE(h.p.running);
    EXPECT_EQ(h.p.reason, "PX4 failsafe");
  }
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());
    h.p.plan = makeTerminalPlan(CMD_LAND);
    h.p.plan_valid = true;
    h.fmu.set(true, kPatrolNavState, kExecutorId);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.state == "LAND" && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LAND;
      }, 10s));

    h.fmu.set(true, VS::NAVIGATION_STATE_POSCTL, 0, /*failsafe=*/false);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.state == "DEACTIVATED";}, 5s));
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.failed);
    EXPECT_FALSE(h.p.running);
    EXPECT_EQ(h.p.reason, "mode changed");
  }
}

TEST(PatrolCompletion, FailsafeDuringFinalRtlMarksDeactivatedNotDone)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.p.plan = makeTerminalPlan(CMD_RTL);
  h.p.plan_valid = true;
  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.state == "RTL" && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_RTL && !h.mode->isActive();
    }, 10s));
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.finished);

  // PX4 triggers a failsafe during final Return (e.g. GPS lost -> Land failsafe, executor deactivated).
  h.fmu.set(true, VS::NAVIGATION_STATE_AUTO_LAND, 0, /*failsafe=*/true);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.state == "DEACTIVATED";}, 5s))
    << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_FALSE(h.p.running);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.failed);
  EXPECT_EQ(h.p.state, "DEACTIVATED");
  EXPECT_EQ(h.p.reason, "PX4 failsafe");
  ASSERT_FALSE(h.snapshots.empty());
  EXPECT_EQ(h.snapshots.back().state, "DEACTIVATED");
  EXPECT_FALSE(h.snapshots.back().finished);
  EXPECT_EQ(h.snapshots.back().reason, "PX4 failsafe");
}

TEST(PatrolCompletion, NonFailsafeTakeoverDuringFinalRtlMarksDoneHandedOver)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.p.plan = makeTerminalPlan(CMD_RTL);
  h.p.plan_valid = true;
  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.state == "RTL" && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_RTL && !h.mode->isActive();
    }, 10s));
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.finished);

  // Onboard landing-spot check (LZ_CHECK, external nav_state 24, executor 2) takes over Return without failsafe.
  h.fmu.set(true, kLzCheckNavState, 2, /*failsafe=*/false);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.state == "DONE";}, 5s))
    << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_FALSE(h.p.running);
  EXPECT_TRUE(h.p.finished);
  EXPECT_FALSE(h.p.failed);
  EXPECT_EQ(h.p.state, "DONE");
  EXPECT_EQ(h.p.reason, drone_patrol::kReturnHandedOver);
  ASSERT_FALSE(h.snapshots.empty());
  EXPECT_EQ(h.snapshots.back().state, "DONE");
  EXPECT_TRUE(h.snapshots.back().finished);
  EXPECT_EQ(h.snapshots.back().reason, drone_patrol::kReturnHandedOver);
}

TEST(PatrolCompletion, MidPatrolFailureHoldRejectedFallsBackToLandAndDescend)
{
  using VS = px4_msgs::msg::VehicleStatus;

  // 1. AUTO_LOITER rejected on mid-patrol failure -> falls back to AUTO_LAND.
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());

    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LOITER);
    h.p.plan = makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f);   // distant waypoint: remains in PATROL
    h.p.plan_valid = true;
    h.fmu.set(true, kPatrolNavState, kExecutorId);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.mode->isActive() && h.p.state == "PATROL";}, 5s));
    h.fmu.setLocalPositionValid(false);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.failed && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LAND && !h.mode->isActive();
      }, 10s)) << "state " << h.p.state << " reason " << h.p.reason << " nav " << int(h.fmu.navState());

    EXPECT_TRUE(h.p.failed);
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.running);
    EXPECT_EQ(h.p.state, "FAILED");
    EXPECT_EQ(h.p.reason, "local position invalid during PATROL");
    const std::vector<uint8_t> expected{
      kPatrolNavState,
      VS::NAVIGATION_STATE_AUTO_LOITER,
      VS::NAVIGATION_STATE_AUTO_LAND};
    EXPECT_EQ(h.fmu.requestedNavStates(), expected);
  }

  // 2. Both AUTO_LOITER and AUTO_LAND rejected on mid-patrol failure -> falls back to DESCEND.
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());

    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LOITER);
    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LAND);
    h.p.plan = makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f);
    h.p.plan_valid = true;
    h.fmu.set(true, kPatrolNavState, kExecutorId);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.mode->isActive() && h.p.state == "PATROL";}, 5s));
    h.fmu.setLocalPositionValid(false);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.failed && h.fmu.navState() == VS::NAVIGATION_STATE_DESCEND && !h.mode->isActive();
      }, 10s)) << "state " << h.p.state << " reason " << h.p.reason << " nav " << int(h.fmu.navState());

    EXPECT_TRUE(h.p.failed);
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.running);
    EXPECT_EQ(h.p.state, "FAILED");
    const std::vector<uint8_t> expected{
      kPatrolNavState,
      VS::NAVIGATION_STATE_AUTO_LOITER,
      VS::NAVIGATION_STATE_AUTO_LAND,
      VS::NAVIGATION_STATE_DESCEND};
    EXPECT_EQ(h.fmu.requestedNavStates(), expected);
  }
}

TEST(PatrolCompletion, FailsafeReactivationHoldsWithoutResumingAcrossRepeatedCycles)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  h.applyPlan(makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f));   // distant waypoint: remains actively flying leg 0
  h.fmu.set(true, kPatrolNavState, kExecutorId);

  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.mode->isActive() && h.p.state == "PATROL" && h.fmu.gotoSetpointCount() > 0;
    }, 5s));
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.deactivated_by_failsafe);

  // 1. Mid-patrol PX4 failsafe (e.g. GPS lost -> AUTO_LAND, executor deactivated).
  h.fmu.set(true, VS::NAVIGATION_STATE_AUTO_LAND, 0, /*failsafe=*/true);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.state == "DEACTIVATED" && !h.executor->isInCharge() && !h.mode->isActive();
    }, 5s));
  spinUntil(h.exec, [] {return false;}, 100ms);

  EXPECT_FALSE(h.p.running);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.failed);
  EXPECT_TRUE(h.p.deactivated_by_failsafe);
  EXPECT_EQ(h.p.reason, "PX4 failsafe");

  const size_t goto_after_failsafe = h.fmu.gotoSetpointCount();
  const size_t snap_after_failsafe = h.snapshots.size();

  // 2. Failsafe clears while airborne -> PX4 restores user_intended_mode (PATROL) and hands control back.
  h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.executor->isInCharge() && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LOITER;
    }, 5s)) << "state " << h.p.state << " nav " << int(h.fmu.navState());
  spinUntil(h.exec, [] {return false;}, 200ms);

  EXPECT_FALSE(h.mode->isActive());
  EXPECT_EQ(h.fmu.gotoSetpointCount(), goto_after_failsafe) << "stale goto setpoint published after failsafe recovery";
  EXPECT_EQ(h.p.state, "HOLD");
  EXPECT_FALSE(h.p.running);
  EXPECT_FALSE(h.p.finished);
  EXPECT_FALSE(h.p.failed);
  EXPECT_TRUE(h.p.deactivated_by_failsafe);
  EXPECT_EQ(h.p.reason, "PX4 failsafe");
  for (size_t i = snap_after_failsafe; i < h.snapshots.size(); ++i) {
    EXPECT_NE(h.snapshots[i].state, "PATROL");
    EXPECT_NE(h.snapshots[i].state, "TAKEOFF");
    EXPECT_FALSE(h.snapshots[i].running);
  }
  EXPECT_EQ(h.fmu.requestedNavStates(),
            (std::vector<uint8_t>{kPatrolNavState, VS::NAVIGATION_STATE_AUTO_LOITER}));

  // 3. Repeated failsafe -> recovery while holding still refuses to resume PATROL.
  h.fmu.set(true, VS::NAVIGATION_STATE_DESCEND, 0, /*failsafe=*/true);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {return !h.executor->isInCharge();}, 5s));
  EXPECT_FALSE(h.p.running);
  EXPECT_TRUE(h.p.deactivated_by_failsafe);
  EXPECT_EQ(h.p.reason, "PX4 failsafe");

  h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.executor->isInCharge() && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LOITER;
    }, 5s));
  spinUntil(h.exec, [] {return false;}, 200ms);

  EXPECT_FALSE(h.mode->isActive());
  EXPECT_EQ(h.fmu.gotoSetpointCount(), goto_after_failsafe);
  EXPECT_EQ(h.p.state, "HOLD");
  EXPECT_FALSE(h.p.running);
  EXPECT_TRUE(h.p.deactivated_by_failsafe);
  EXPECT_EQ(h.p.reason, "PX4 failsafe");
  EXPECT_EQ(h.fmu.requestedNavStates(),
            (std::vector<uint8_t>{
              kPatrolNavState,
              VS::NAVIGATION_STATE_AUTO_LOITER,
              VS::NAVIGATION_STATE_AUTO_LOITER}));
}

TEST(PatrolCompletion, FailsafeReactivationHoldRejectedFallsBackToLandAndDescend)
{
  using VS = px4_msgs::msg::VehicleStatus;

  // 1. AUTO_LOITER rejected on failsafe reactivation -> falls back to AUTO_LAND.
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());

    h.applyPlan(makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f));
    h.fmu.set(true, kPatrolNavState, kExecutorId);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.mode->isActive() && h.p.state == "PATROL" && h.fmu.gotoSetpointCount() > 0;
      }, 5s));

    h.fmu.set(true, VS::NAVIGATION_STATE_AUTO_LAND, 0, /*failsafe=*/true);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.state == "DEACTIVATED" && !h.executor->isInCharge() && !h.mode->isActive();
      }, 5s));
    spinUntil(h.exec, [] {return false;}, 100ms);
    const size_t goto_after_failsafe = h.fmu.gotoSetpointCount();

    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LOITER);
    h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.executor->isInCharge() && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LAND && !h.mode->isActive();
      }, 10s)) << "state " << h.p.state << " nav " << int(h.fmu.navState());
    spinUntil(h.exec, [] {return false;}, 150ms);

    EXPECT_EQ(h.fmu.gotoSetpointCount(), goto_after_failsafe);
    EXPECT_FALSE(h.p.running);
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.failed);
    EXPECT_TRUE(h.p.deactivated_by_failsafe);
    EXPECT_EQ(h.p.reason, "PX4 failsafe");
    EXPECT_EQ(h.fmu.requestedNavStates(),
              (std::vector<uint8_t>{
                kPatrolNavState,
                VS::NAVIGATION_STATE_AUTO_LOITER,
                VS::NAVIGATION_STATE_AUTO_LAND}));
  }

  // 2. Both AUTO_LOITER and AUTO_LAND rejected on failsafe reactivation -> falls back to DESCEND.
  {
    PatrolHarness h;
    ASSERT_TRUE(h.registerAndWaitReady());

    h.applyPlan(makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f));
    h.fmu.set(true, kPatrolNavState, kExecutorId);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.mode->isActive() && h.p.state == "PATROL" && h.fmu.gotoSetpointCount() > 0;
      }, 5s));

    h.fmu.set(true, VS::NAVIGATION_STATE_AUTO_LAND, 0, /*failsafe=*/true);
    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.p.state == "DEACTIVATED" && !h.executor->isInCharge() && !h.mode->isActive();
      }, 5s));
    spinUntil(h.exec, [] {return false;}, 100ms);
    const size_t goto_after_failsafe = h.fmu.gotoSetpointCount();

    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LOITER);
    h.fmu.rejectNavState(VS::NAVIGATION_STATE_AUTO_LAND);
    h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);

    ASSERT_TRUE(spinUntil(h.exec, [&]() {
        return h.executor->isInCharge() && h.fmu.navState() == VS::NAVIGATION_STATE_DESCEND && !h.mode->isActive();
      }, 10s)) << "state " << h.p.state << " nav " << int(h.fmu.navState());
    spinUntil(h.exec, [] {return false;}, 150ms);

    EXPECT_EQ(h.fmu.gotoSetpointCount(), goto_after_failsafe);
    EXPECT_FALSE(h.p.running);
    EXPECT_FALSE(h.p.finished);
    EXPECT_FALSE(h.p.failed);
    EXPECT_TRUE(h.p.deactivated_by_failsafe);
    EXPECT_EQ(h.p.reason, "PX4 failsafe");
    EXPECT_EQ(h.fmu.requestedNavStates(),
              (std::vector<uint8_t>{
                kPatrolNavState,
                VS::NAVIGATION_STATE_AUTO_LOITER,
                VS::NAVIGATION_STATE_AUTO_LAND,
                VS::NAVIGATION_STATE_DESCEND}));
  }
}

TEST(PatrolCompletion, FreshPlanFromFailsafeHoldStartsCleanlyWithoutSpuriousDeactivated)
{
  using VS = px4_msgs::msg::VehicleStatus;
  PatrolHarness h;
  ASSERT_TRUE(h.registerAndWaitReady());

  // 1. Plan 1 flies -> mid-patrol failsafe -> recovery -> executor holds in AUTO_LOITER (still in charge).
  h.applyPlan(makeTerminalPlan(CMD_RTL, /*wp_x=*/200.f));
  h.fmu.set(true, kPatrolNavState, kExecutorId);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.mode->isActive() && h.p.state == "PATROL" && h.fmu.gotoSetpointCount() > 0;
    }, 5s));

  h.fmu.set(true, VS::NAVIGATION_STATE_AUTO_LAND, 0, /*failsafe=*/true);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.state == "DEACTIVATED" && !h.executor->isInCharge();
    }, 5s));

  h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.executor->isInCharge() && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_LOITER;
    }, 5s));
  // Ensure ModeExecutorBase has processed at least one AUTO_LOITER VehicleStatus (_prev_nav_state == kModeIDLoiter).
  spinUntil(h.exec, [] {return false;}, 150ms);

  ASSERT_TRUE(h.executor->isInCharge());
  ASSERT_FALSE(h.p.running);
  ASSERT_TRUE(h.p.deactivated_by_failsafe);

  // 2. Operator sends a fresh plan (plan_seq=2) while executor is still in charge in AUTO_LOITER, then drone_core
  // switches PX4 back to kPatrolNavState (triggering mode_executor.cpp:297-298 onDeactivate(Other) + onActivate()).
  PatrolPlan plan2 = makeTerminalPlan(CMD_RTL, /*wp_x=*/10.f);
  plan2.plan_seq = 2;
  h.applyPlan(plan2);

  EXPECT_FALSE(h.p.deactivated_by_failsafe);
  EXPECT_FALSE(h.p.running);
  EXPECT_EQ(h.p.state, "IDLE");
  EXPECT_TRUE(h.p.reason.empty());

  const size_t goto_before_plan2_fly = h.fmu.gotoSetpointCount();
  h.fmu.set(true, kPatrolNavState, kExecutorId, /*failsafe=*/false);

  // Waypoint 0 (at x=10) is reached and advances to final RTL.
  ASSERT_TRUE(spinUntil(h.exec, [&]() {
      return h.p.state == "RTL" && h.fmu.navState() == VS::NAVIGATION_STATE_AUTO_RTL;
    }, 10s)) << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_GT(h.fmu.gotoSetpointCount(), goto_before_plan2_fly);
  EXPECT_TRUE(h.p.running);
  EXPECT_FALSE(h.p.failed) << h.p.reason;

  // Complete RTL + disarm -> DONE.
  h.fmu.publishModeCompleted(VS::NAVIGATION_STATE_AUTO_RTL, px4_msgs::msg::ModeCompleted::RESULT_SUCCESS);
  spinUntil(h.exec, [] {return false;}, 150ms);
  h.fmu.set(false, VS::NAVIGATION_STATE_AUTO_RTL, 0);
  ASSERT_TRUE(spinUntil(h.exec, [&]() {return h.p.finished;}, 5s))
    << "state " << h.p.state << " reason " << h.p.reason;
  EXPECT_EQ(h.p.state, "DONE");

  // Verify NO spurious DEACTIVATED or FAILED snapshot was emitted on plan_seq 2.
  bool saw_plan2_patrol = false;
  for (const auto & s : h.snapshots) {
    if (s.plan_seq != 2u) {continue;}
    EXPECT_NE(s.state, "DEACTIVATED") << "spurious DEACTIVATED on fresh plan_seq 2 (" << s.reason << ")";
    EXPECT_FALSE(s.failed) << s.reason;
    if (s.state == "PATROL" && s.running) {saw_plan2_patrol = true;}
  }
  EXPECT_TRUE(saw_plan2_patrol);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
