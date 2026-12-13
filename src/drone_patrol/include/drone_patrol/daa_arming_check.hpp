// The onboard DAA arming check as a plain PX4 arming check, answered on its own thread. Header only: drone_patrol and
// drone_landing each register one, so PX4 always holds one while either process answers.
//
// Why two, from two processes: PX4 v1.18 still drops a plain check silently after 4 missed replies and then allows
// arming (fail-open, externalChecks.cpp:275-283; drone_patrol/registration_watch.hpp). Registering again takes a
// moment and nothing on v1.18 refuses arming meanwhile: unresponsive or missing external modes block arming only into
// themselves (externalChecks.cpp:134-139, :211-219, :328-365), and arm authorization (COM_ARM_AUTH_REQ) is a MAVLink
// lease that can't be revoked once granted (Arming/ArmAuthorization/ArmAuthorization.cpp:206-211). So the gate is kept up by
// redundancy: both checks apply the same rule (patrol_rules.hpp daa_arming_failure) to the same inputs, either one
// failing refuses arming, and a process that stalls, crashes or registers again leaves the other's in force.
//
// Why its own thread: a reply has to reach PX4 within 50 ms of its request, every 300 ms (externalChecks.cpp:225-320).
// The nodes' main threads block for seconds while px4_ros2 registers a mode (message compatibility check,
// registration round trip, setpoint type handshake: lib release/1.18 mode.cpp:88-108, :175-284,
// registration.cpp:69-190); answering this check there made it miss requests. Here
// the requests are answered by a dedicated executor that never blocks, and registration is asynchronous
// (plain_check_registrar.hpp: make before break, no unregister of an id PX4 may have dropped).
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_ros2/components/health_and_arming_checks.hpp>
#include <px4_msgs/msg/arming_check_reply.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/register_ext_component_request.hpp>
#include <px4_msgs/msg/unregister_ext_component.hpp>
#include <drone_interfaces/msg/traffic_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "drone_patrol/patrol_rules.hpp"
#include "drone_patrol/plain_check_registrar.hpp"
#include "drone_patrol/registration_watch.hpp"

#include <chrono>
#include <cstring>
#include <mutex>
#include <random>
#include <string>
#include <thread>

namespace drone_patrol {

class DaaArmingCheck
{
public:
  struct State { bool in_force{false}; std::string problem; };

  // name: PX4 component name (< 25 chars), distinct per process. Reads the node's bool parameter "bvlos_mode".
  DaaArmingCheck(rclcpp::Node & node, const std::string & drone, const std::string & prefix, const std::string & name)
  : _node(node), _name(name), _watch(name + " (DAA arming check)"), _rng(std::random_device{}())
  {
    _group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = _group;
    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _reply_pub = node.create_publisher<px4_msgs::msg::ArmingCheckReply>(prefix + "fmu/in/arming_check_reply" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ArmingCheckReply>(), 1);
    _register_pub = node.create_publisher<px4_msgs::msg::RegisterExtComponentRequest>(
      prefix + "fmu/in/register_ext_component_request" + px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentRequest>(), 1);
    _unregister_pub = node.create_publisher<px4_msgs::msg::UnregisterExtComponent>(
      prefix + "fmu/in/unregister_ext_component" + px4_ros2::getMessageNameVersion<px4_msgs::msg::UnregisterExtComponent>(), 1);
    _request_sub = node.create_subscription<px4_msgs::msg::ArmingCheckRequest>(prefix + "fmu/out/arming_check_request" + px4_ros2::getMessageNameVersion<px4_msgs::msg::ArmingCheckRequest>(),
        px4_qos, [this](px4_msgs::msg::ArmingCheckRequest::SharedPtr m) {onRequest(*m);}, opts);
    _register_reply_sub = node.create_subscription<px4_msgs::msg::RegisterExtComponentReply>(
      prefix + "fmu/out/register_ext_component_reply" + px4_ros2::getMessageNameVersion<px4_msgs::msg::RegisterExtComponentReply>(), px4_qos,
      [this](px4_msgs::msg::RegisterExtComponentReply::SharedPtr m) {onRegisterReply(*m);}, opts);
    _traffic_sub = node.create_subscription<drone_interfaces::msg::TrafficStatus>(
      "/" + drone + "/traffic/status", rclcpp::QoS(1).reliable(),
      [this](drone_interfaces::msg::TrafficStatus::SharedPtr m) {
        _surveillance_ok = m->surveillance_ok;
        _surveillance_problem = m->surveillance_problem;
        _traffic_rx = std::chrono::steady_clock::now();
      }, opts);
    _caps_sub = node.create_subscription<std_msgs::msg::String>(
      "/" + drone + "/capabilities", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {
        int v = 0;
        _nav_traff_avoid_known = extract_nav_traff_avoid(m->data, v);
        if (_nav_traff_avoid_known) {_nav_traff_avoid = v;}
      }, opts);
    _bvlos_sub = node.create_subscription<std_msgs::msg::Bool>(
      "/" + drone + "/bvlos_mode", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::SharedPtr m) {_bvlos_topic = m->data;}, opts);
    _timer = node.create_wall_timer(std::chrono::milliseconds(100), [this]() {onTick();}, _group);
    _executor.add_callback_group(_group, node.get_node_base_interface());
    _thread = std::thread([this]() {_executor.spin();});
  }

  ~DaaArmingCheck()
  {
    _executor.cancel();
    if (_thread.joinable()) {_thread.join();}
    std::lock_guard<std::mutex> lock(_mutex);
    if (const auto id = _reg.unregisterOnStop()) {   // clean stop: PX4 removes it now instead of after 4 misses
      px4_msgs::msg::UnregisterExtComponent u{};
      std::strncpy(reinterpret_cast<char *>(u.name.data()), _name.c_str(), u.name.size() - 1);
      u.arming_check_id = static_cast<int8_t>(*id);
      u.mode_id = -1;
      u.mode_executor_id = -1;
      u.timestamp = 0;
      _unregister_pub->publish(u);
    }
  }

  // As of now: a check whose thread hasn't run for kStallLostS is not in force, even before that thread notices.
  State state() const
  {
    std::lock_guard<std::mutex> lock(_mutex);
    const double gap = _last_run < 0.0 ? 0.0 : mono() - _last_run;
    if (_state.in_force && gap >= kStallLostS) {
      char b[96];
      std::snprintf(b, sizeof(b), "PX4 dropped the %s DAA arming check (its thread stalled %.1f s)", _name.c_str(), gap);
      return State{false, b};
    }
    return _state;
  }

private:
  static double mono()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void onRequest(const px4_msgs::msg::ArmingCheckRequest & m)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    const auto id = _reg.answerId();
    if (!id) {return;}
    ran(mono());
    _watch.requestSeen(m.request_id, mono());
    _watch.maskSeen(*id >= 0 && *id < 32 && ((m.valid_registrations_mask >> *id) & 1u) != 0, mono());
    // Maybe dropped (and the slot maybe given to someone else): don't answer under it, register again (onTick).
    if (_watch.lost()) {return;}
    px4_msgs::msg::ArmingCheckReply reply{};
    reply.registration_id = static_cast<uint8_t>(*id);
    reply.request_id = m.request_id;
    reply.can_arm_and_run = true;
    px4_ros2::HealthAndArmingCheckReporter reporter(reply);
    const std::string fail = failure();
    if (!fail.empty()) {
      reporter.armingCheckFailureExt(px4_ros2::events::ID("check_daa_health"), px4_ros2::events::Log::Error,
          fail.c_str());
    }
    reply.timestamp = 0;   // PX4 stamps it on receipt; it drops replies older than 300 ms (externalChecks.cpp:237)
    _reply_pub->publish(reply);
    _watch.replied();
  }

  std::string failure()
  {
    bool bvlos_param = false;
    _node.get_parameter("bvlos_mode", bvlos_param);
    const double age_s = _traffic_rx == std::chrono::steady_clock::time_point{} ? -1.0 :
      std::chrono::duration<double>(std::chrono::steady_clock::now() - _traffic_rx).count();
    return daa_arming_failure(_bvlos_topic || bvlos_param, _nav_traff_avoid_known, _nav_traff_avoid, age_s,
        _surveillance_ok, _surveillance_problem);
  }

  void onRegisterReply(const px4_msgs::msg::RegisterExtComponentReply & m)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    const double now = mono();
    switch (_reg.replyReceived(m.request_id, m.success, m.arming_check_id, now)) {
      case PlainCheckRegistrar::Reply::Registered:
        _watch.registered(now);
        if (const auto old = _reg.replacedId()) {
          RCLCPP_WARN(_node.get_logger(), "%s registered again as arming check %d (id %d no longer answered)",
              _name.c_str(), m.arming_check_id, *old);
        } else {
          RCLCPP_INFO(_node.get_logger(), "%s registered as arming check %d", _name.c_str(), m.arming_check_id);
        }
        break;
      case PlainCheckRegistrar::Reply::Refused:
        RCLCPP_ERROR(_node.get_logger(), "PX4 refused to register %s; retrying", _name.c_str());
        break;
      case PlainCheckRegistrar::Reply::Ignored:
        break;
    }
    updateState();
  }

  void onTick()
  {
    std::lock_guard<std::mutex> lock(_mutex);
    const double now = mono();
    ran(now);
    const bool lost = _watch.lost();
    if (lost && _reg.answerId()) {
      RCLCPP_ERROR(_node.get_logger(), "CRITICAL: %s; registering it again", _watch.problem().c_str());
      _watch.unregistered();
    }
    if (const auto send = _reg.tick(now, lost, _rng())) {
      px4_msgs::msg::RegisterExtComponentRequest r{};
      std::strncpy(reinterpret_cast<char *>(r.name.data()), _name.c_str(), r.name.size() - 1);
      r.request_id = send->request_id;
      r.px4_ros2_api_version = px4_msgs::msg::RegisterExtComponentRequest::LATEST_PX4_ROS2_API_VERSION;
      r.register_arming_check = true;
      r.timestamp = 0;   // PX4 stamps it on receipt, like the lib (registration.cpp:117)
      _register_pub->publish(r);
    }
    updateState();
  }

  // This thread ran again (the 100 ms timer or a request): a gap >= kStallLostS means PX4 may have dropped the check.
  void ran(double now)
  {
    _watch.ranAfter(_last_run < 0.0 ? 0.0 : now - _last_run);
    _last_run = now;
  }

  void updateState()
  {
    _state.in_force = _reg.answerId().has_value() && _watch.inForce();
    if (_state.in_force) {
      _state.problem.clear();
    } else if (_reg.answerId()) {
      _state.problem = _watch.problem();
    } else if (_reg.replacedId()) {
      _state.problem = "PX4 dropped the " + _name + " DAA arming check; registering it again";
    } else {
      _state.problem = _name + " DAA arming check not registered with PX4";
    }
  }

  rclcpp::Node & _node;
  const std::string _name;
  mutable std::mutex _mutex;
  RegistrationWatch _watch;
  PlainCheckRegistrar _reg;
  State _state{false, "DAA arming check not registered with PX4"};
  std::mt19937_64 _rng;
  double _last_run{-1.0};
  bool _bvlos_topic{false};
  bool _nav_traff_avoid_known{false};
  int _nav_traff_avoid{1};
  bool _surveillance_ok{false};
  std::string _surveillance_problem{"traffic status missing"};
  std::chrono::steady_clock::time_point _traffic_rx{};
  rclcpp::CallbackGroup::SharedPtr _group;
  rclcpp::executors::SingleThreadedExecutor _executor;
  std::thread _thread;
  rclcpp::Publisher<px4_msgs::msg::ArmingCheckReply>::SharedPtr _reply_pub;
  rclcpp::Publisher<px4_msgs::msg::RegisterExtComponentRequest>::SharedPtr _register_pub;
  rclcpp::Publisher<px4_msgs::msg::UnregisterExtComponent>::SharedPtr _unregister_pub;
  rclcpp::Subscription<px4_msgs::msg::ArmingCheckRequest>::SharedPtr _request_sub;
  rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr _register_reply_sub;
  rclcpp::Subscription<drone_interfaces::msg::TrafficStatus>::SharedPtr _traffic_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr _caps_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr _bvlos_sub;
  rclcpp::TimerBase::SharedPtr _timer;
};

}  // namespace drone_patrol
