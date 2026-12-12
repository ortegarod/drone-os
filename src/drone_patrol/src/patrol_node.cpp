// drone_patrol: "PATROL" PX4 external mode + mode executor for one drone.
//
// Built on px4-ros2-interface-lib 1.4.0 (90bc476), PX4 v1.15.4, px4_msgs 1.15.
//  - Mode: ModeBase (lib components/mode.hpp:103) flying drone_core's plan with GotoSetpointType
//    (lib control/setpoint_types/goto.hpp:44-50; PX4 msg/GotoSetpoint.msg:17-18 max_horizontal_speed).
//  - Executor: ModeExecutorBase (lib components/mode_executor.hpp:52). PX4 hands the executor control when its
//    owned mode is selected and the vehicle is armed (lib src/components/mode_executor.cpp:296-307).
//    Airborne: straight to PATROL. Landed: takeoff (NAV_TAKEOFF, param7 AMSL: mode_executor.cpp:217-230) first.
//    End: RTL / LAND item -> rtl()/land(); otherwise Hold. Leg timeout or other failure -> mission failed + Hold.
//    The onboard landing-spot check (drone_landing) taking over that final Return is the patrol's success.
//  - Topics: plan in (/<drone>/patrol/plan), status out (/<drone>/patrol/status, 5 Hz heartbeat).
//  - PX4 drops a registration whose replies stop for ~1 s and tells nobody (drone_patrol/registration_watch.hpp).
//    The node watches PATROL (failsafe_flags) and the DAA check (its own replies), reports a drop in PatrolStatus
//    within 0.2 s, and registers everything again once PX4 says disarmed. Armed, it stays reported (drone_core and
//    the fleet API alert on it; in BVLOS mode drone_core treats it like surveillance loss).
#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/components/health_and_arming_checks.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/control/setpoint_types/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <drone_interfaces/msg/patrol_plan.hpp>
#include <drone_interfaces/msg/patrol_status.hpp>
#include <drone_interfaces/msg/traffic_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include "drone_patrol/patrol_rules.hpp"
#include "drone_patrol/fmu_wait.hpp"
#include "drone_patrol/graceful_stop.hpp"
#include "drone_patrol/registration_watch.hpp"
#include <Eigen/Core>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>

using namespace std::chrono_literals;
using drone_interfaces::msg::PatrolPlan;
using drone_interfaces::msg::PatrolStatus;

static constexpr uint16_t CMD_WAYPOINT = 16, CMD_RTL = 20, CMD_LAND = 21;
static const char * kModeName = "PATROL";   // < 25 chars (lib mode.hpp Settings::name)

// Shared mission progress (single-threaded executor: all callbacks run on the node's thread).
struct Progress {
  PatrolPlan plan;
  bool plan_valid{false};
  uint16_t current{0};
  std::string state{"IDLE"};
  bool running{false}, finished{false}, failed{false};
  std::string reason;
  uint16_t total() const {return static_cast<uint16_t>(plan.points.size());}
  bool endItem(uint16_t i) const
  {
    return i >= total() || plan.points[i].command == CMD_RTL || plan.points[i].command == CMD_LAND;
  }
  void fail(const std::string & why)
  {
    failed = true; running = false; reason = why; state = "FAILED";
    if (changed) {changed();}
  }
  // Publishes PatrolStatus at once (set by PatrolNode). Called on every item advance and failure, so
  // drone_core sees the new current_item before the executor switches PX4 to the next mode.
  std::function<void()> changed;
};

class PatrolMode : public px4_ros2::ModeBase
{
public:
  PatrolMode(rclcpp::Node & node, Progress & p, const std::string & prefix)
  : ModeBase(node, Settings{kModeName, false}, prefix), _p(p)
  {
    _goto = std::make_shared<px4_ros2::GotoSetpointType>(*this);
    _pos = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
    _att = std::make_shared<px4_ros2::OdometryAttitude>(*this);
  }

  void onActivate() override
  {
    _p.state = "PATROL";
    _leg_started = false;
    _first_leg = true;   // first leg after (re)activation: course from the current position
    RCLCPP_INFO(node().get_logger(), "PATROL active, item %u/%u", _p.current, _p.total());
  }
  void onDeactivate() override {_leg_started = false;}

  void updateSetpoint(float /*dt_s*/) override
  {
    if (!_p.plan_valid || _p.failed || _p.finished) {
      if (!_p.plan_valid) {_p.fail("PATROL selected without a plan");}
      completed(px4_ros2::Result::ModeFailureOther);
      return;
    }
    if (_p.endItem(_p.current)) {        // nothing (left) to fly: hand back to the executor
      completed(px4_ros2::Result::Success);
      return;
    }
    if (!_pos->positionXYValid() || !_pos->positionZValid()) {
      _p.fail("local position invalid during PATROL");
      completed(px4_ros2::Result::ModeFailureOther);
      return;
    }
    const auto & wp = _p.plan.points[_p.current];
    const Eigen::Vector3f target{wp.x, wp.y, wp.z};
    const Eigen::Vector3f pos = _pos->positionNed();
    const rclcpp::Time now = node().get_clock()->now();
    if (!_leg_started) {startLeg(pos, target, now);}

    // Nose along the course of the leg (set in startLeg), held while at the point; rate-limited turn.
    // GotoSetpointType::update(position, heading, max_h, max_v, max_heading_rate) (lib 1.4.0 goto.hpp:44-50).
    _goto->update(target, _leg_heading, _p.plan.cruise_speed, _p.plan.max_vertical_speed, kMaxHeadingRate);

    if (!_mid_logged && _leg_heading && _leg_len > 4.f &&
        (pos - target).head<2>().norm() <= 0.5f * _leg_len) {
      _mid_logged = true;
      const float yaw = _att->yaw();
      float err = std::remainder(yaw - *_leg_heading, 2.0f * static_cast<float>(M_PI));
      RCLCPP_INFO(node().get_logger(), "PATROL item %u mid-leg heading %.1f deg vs course %.1f deg (error %.1f deg)",
                  _p.current, deg360(yaw), deg360(*_leg_heading), err * 180.0f / static_cast<float>(M_PI));
    }

    const float radius = wp.acceptance_radius > 0.f ? wp.acceptance_radius : 2.0f;
    const float dist = (pos - target).norm();
    if (!_reached && dist <= radius) {
      _reached = true;
      _reached_at = now;
      RCLCPP_INFO(node().get_logger(), "PATROL item %u reached (%.2f m <= %.2f m)", _p.current, dist, radius);
    }
    if (!_reached) {
      // Timeout is never "reached": fail the mission; the executor switches PX4 to Hold.
      const double elapsed = (now - _leg_start).seconds();
      if (elapsed >= _leg_timeout_s) {
        char why[160];
        std::snprintf(why, sizeof(why), "waypoint %u not reached within %.0f s (timeout)", _p.current, _leg_timeout_s);
        _p.fail(why);
        RCLCPP_WARN(node().get_logger(), "%s", why);
        completed(px4_ros2::Result::Timeout);
      }
      return;
    }
    if ((now - _reached_at).seconds() < wp.hold_time) {return;}
    _p.current++;
    _leg_started = false;
    if (_p.changed) {_p.changed();}   // before completed(): the executor's RTL follows within ms
    if (_p.endItem(_p.current)) {
      RCLCPP_INFO(node().get_logger(), "PATROL legs complete at item %u", _p.current);
      completed(px4_ros2::Result::Success);
    }
  }

private:
  void startLeg(const Eigen::Vector3f & pos, const Eigen::Vector3f & target, const rclcpp::Time & now)
  {
    // Leg timeout, computed once at leg start from the full 3D leg length and the speed PX4 will fly
    // (drone_patrol::leg_timeout_s).
    const float cruise = drone_patrol::flown_speed(_p.plan.cruise_speed, _p.plan.effective_cruise_speed);
    _leg_timeout_s = drone_patrol::leg_timeout_s((target - pos).norm(), cruise, _p.plan.timeout_multiplier);
    _leg_start = now;
    _leg_started = true;
    _reached = false;
    _mid_logged = false;
    // Course: from the previous point, or from the current position on the first leg after activation
    // (start/resume). NED: heading = atan2(dEast, dNorth). Legs with < 1 m horizontal travel keep the
    // previous heading (none on the first leg: PX4 then holds the current heading).
    Eigen::Vector3f from = pos;
    if (!_first_leg && _p.current > 0) {
      const auto & prev = _p.plan.points[_p.current - 1];
      from = Eigen::Vector3f{prev.x, prev.y, prev.z};
    }
    _first_leg = false;
    const Eigen::Vector2f d = (target - from).head<2>();
    _leg_len = (target - pos).head<2>().norm();
    if (d.norm() >= 1.0f) {_leg_heading = std::atan2(d.y(), d.x());}
    if (_leg_heading) {
      RCLCPP_INFO(node().get_logger(), "PATROL item %u course %.1f deg", _p.current, deg360(*_leg_heading));
    }
    RCLCPP_INFO(node().get_logger(), "PATROL item %u: %.1f m at up to %.1f m/s (timeout %.0f s)", _p.current,
                (target - pos).norm(), cruise, _leg_timeout_s);
  }

  static float deg360(float rad)
  {
    float d = rad * 180.0f / static_cast<float>(M_PI);
    return d < 0.f ? d + 360.f : d;
  }
  static constexpr float kMaxHeadingRate = 0.785f;   // rad/s (45 deg/s): turn toward the new course smoothly

  Progress & _p;
  std::shared_ptr<px4_ros2::OdometryAttitude> _att;
  std::optional<float> _leg_heading;
  float _leg_len{0.f};
  bool _first_leg{true}, _mid_logged{false};
  std::shared_ptr<px4_ros2::GotoSetpointType> _goto;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _pos;
  bool _leg_started{false}, _reached{false};
  rclcpp::Time _leg_start, _reached_at;
  double _leg_timeout_s{60.0};
};

class PatrolExecutor : public px4_ros2::ModeExecutorBase
{
public:
  PatrolExecutor(rclcpp::Node & node, PatrolMode & mode, Progress & p, const std::string & prefix)
  : ModeExecutorBase(node, Settings{}, mode, prefix), _node(node), _p(p)
  {
    // PX4's land detector: estimator_status_flags.cs_in_air = !vehicle_land_detected.landed (EKF2.cpp:2547-2573),
    // bridged by PX4 v1.15.4 (dds_topics.yaml:26); vehicle_land_detected itself is not.
    _flags_sub = node.create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
      prefix + "fmu/out/estimator_status_flags", rclcpp::QoS(1).best_effort(),
      [this](px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg) {
        _in_air = msg->cs_in_air;
        _in_air_rx = std::chrono::steady_clock::now();
      });
  }

  void onActivate() override
  {
    if (!_p.plan_valid) {
      _p.fail("PATROL selected without a plan");
      return hold();
    }
    if (_p.finished || _p.failed) {
      return hold();
    }
    _p.running = true;
    const double in_air_age_s = _in_air_rx == std::chrono::steady_clock::time_point{} ? -1.0 :
      std::chrono::duration<double>(std::chrono::steady_clock::now() - _in_air_rx).count();
    const bool take_off = drone_patrol::should_take_off(in_air_age_s, _in_air, _p.plan.takeoff_altitude_amsl);
    if (in_air_age_s < 0.0 || in_air_age_s > drone_patrol::kLandedStaleS) {
      RCLCPP_WARN(_node.get_logger(), "Executor: PX4 land detector input %s; using drone_core's plan (%s)",
                  in_air_age_s < 0.0 ? "not received" : "stale", take_off ? "on the ground" : "in the air");
    }
    if (take_off) {
      if (!std::isfinite(_p.plan.takeoff_altitude_amsl)) {
        _p.fail("START from the ground without a takeoff altitude");
        return hold();
      }
      _p.state = "TAKEOFF";
      RCLCPP_INFO(_node.get_logger(), "Executor: takeoff to %.1f m AMSL", _p.plan.takeoff_altitude_amsl);
      takeoff([this](px4_ros2::Result r) {
          if (r != px4_ros2::Result::Success) {return onStepFailed("takeoff", r);}
          runPatrol();
        }, _p.plan.takeoff_altitude_amsl);
    } else {
      runPatrol();
    }
  }

  void onDeactivate(DeactivateReason reason) override
  {
    if (_p.running) {
      _p.running = false;
      _p.state = "DEACTIVATED";
      _p.reason = reason == DeactivateReason::FailsafeActivated ? "PX4 failsafe" : "mode changed";
      RCLCPP_WARN(_node.get_logger(), "Executor deactivated (%s) at item %u", _p.reason.c_str(), _p.current);
    }
  }

private:
  void runPatrol()
  {
    _p.state = "PATROL";
    scheduleMode(ownedMode().id(), [this](px4_ros2::Result r) {
        if (r != px4_ros2::Result::Success) {return onStepFailed("PATROL", r);}
        finish();
      });
  }

  void finish()
  {
    const uint16_t cmd = _p.current < _p.total() ? _p.plan.points[_p.current].command : CMD_WAYPOINT;
    _p.running = false;
    _p.finished = true;
    if (cmd == CMD_RTL) {
      _p.state = "RTL";
      rtl([this](px4_ros2::Result r) {
          const bool deactivated = r == px4_ros2::Result::Deactivated;
          if (!drone_patrol::final_return_completes_patrol(r == px4_ros2::Result::Success, deactivated)) {return;}
          if (deactivated) {   // the landing-spot check (or the pilot) took over the Return: patrol done
            _p.state = "DONE";
            _p.reason = drone_patrol::kReturnHandedOver;
            RCLCPP_INFO(_node.get_logger(), "Executor: %s", drone_patrol::kReturnHandedOver);
            if (_p.changed) {_p.changed();}
            return;
          }
          waitUntilDisarmed([this](px4_ros2::Result) {_p.state = "DONE";});
        });
    } else if (cmd == CMD_LAND) {
      _p.state = "LAND";
      land([this](px4_ros2::Result r) {
          if (r != px4_ros2::Result::Success) {return;}
          waitUntilDisarmed([this](px4_ros2::Result) {_p.state = "DONE";});
        });
    } else {
      _p.state = "DONE";
      hold();
    }
  }

  void onStepFailed(const char * step, px4_ros2::Result r)
  {
    if (r == px4_ros2::Result::Deactivated) {return;}   // user / failsafe took over: onDeactivate reports it
    if (!_p.failed) {_p.fail(std::string(step) + " failed: " + px4_ros2::resultToString(r));}
    RCLCPP_WARN(_node.get_logger(), "Executor: %s -> Hold", _p.reason.c_str());
    hold();
  }

  void hold()
  {
    if (_p.state != "DONE") {_p.state = _p.failed ? "FAILED" : "HOLD";}
    scheduleMode(px4_ros2::ModeBase::kModeIDLoiter, [](px4_ros2::Result) {});
  }

  rclcpp::Node & _node;
  Progress & _p;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr _flags_sub;
  bool _in_air{false};
  std::chrono::steady_clock::time_point _in_air_rx{};
};

class PatrolNode : public rclcpp::Node
{
public:
  PatrolNode()
  : Node("patrol")
  {
    _drone = declare_parameter<std::string>("drone_name", "drone1");
    _bvlos_param = declare_parameter<bool>("bvlos_mode", false);
    std::string ns = declare_parameter<std::string>("px4_namespace", "/fmu/");   // same param as drone_core
    // lib topics are prefix + "fmu/..." (e.g. lib control/setpoint_types/direct_actuators.cpp:16)
    _prefix = ns.size() >= 4 && ns.compare(ns.size() - 4, 4, "fmu/") == 0 ? ns.substr(0, ns.size() - 4) : ns;
    if (_prefix.empty()) {_prefix = "/";}

    _status_pub = create_publisher<PatrolStatus>("/" + _drone + "/patrol/status", rclcpp::QoS(10).reliable());
    _plan_sub = create_subscription<PatrolPlan>("/" + _drone + "/patrol/plan",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](PatrolPlan::SharedPtr msg) {onPlan(*msg);});
    _traffic_sub = create_subscription<drone_interfaces::msg::TrafficStatus>(
        "/" + _drone + "/traffic/status", rclcpp::QoS(1).reliable(),
        [this](drone_interfaces::msg::TrafficStatus::SharedPtr msg) {
          _surveillance_ok = msg->surveillance_ok;
          _surveillance_problem = msg->surveillance_problem;
          _traffic_rx = std::chrono::steady_clock::now();
        });
    _caps_sub = create_subscription<std_msgs::msg::String>(
        "/" + _drone + "/capabilities", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::SharedPtr msg) {
          int v = 0;
          if (drone_patrol::extract_nav_traff_avoid(msg->data, v)) {
            _nav_traff_avoid_known = true;
            _nav_traff_avoid = v;
          } else {
            _nav_traff_avoid_known = false;
          }
        });
    _bvlos_sub = create_subscription<std_msgs::msg::Bool>(
        "/" + _drone + "/bvlos_mode", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::Bool::SharedPtr msg) {_bvlos_topic = msg->data;});
    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _request_sub = create_subscription<px4_msgs::msg::ArmingCheckRequest>(_prefix + "fmu/out/arming_check_request",
        px4_qos, [this](px4_msgs::msg::ArmingCheckRequest::SharedPtr m) {_daa_watch.requestSeen(m->request_id, mono());});
    _failsafe_sub = create_subscription<px4_msgs::msg::FailsafeFlags>(_prefix + "fmu/out/failsafe_flags", px4_qos,
        [this](px4_msgs::msg::FailsafeFlags::SharedPtr m) {
          if (_registered) {_mode_watch.px4Flag(drone_patrol::px4_mode_missing(m->mode_req_other, _mode->id()), mono());}
        });
    _vehicle_status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(_prefix + "fmu/out/vehicle_status", px4_qos,
        [this](px4_msgs::msg::VehicleStatus::SharedPtr m) {
          _armed = m->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
          _vehicle_status_t = mono();
        });
    _status_timer = create_wall_timer(200ms, [this]() {watchRegistration(); publishStatus();});
    _register_timer = create_wall_timer(1s, [this]() {tryRegister();});
    RCLCPP_INFO(get_logger(), "[%s] drone_patrol up, PX4 topic prefix '%s'", _drone.c_str(), _prefix.c_str());
  }

private:
  static double mono()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void checkDaaArming(px4_ros2::HealthAndArmingCheckReporter & reporter)
  {
    _daa_watch.replied();   // the lib publishes the reply right after this callback (health_and_arming_checks.cpp:42-47)
    get_parameter("bvlos_mode", _bvlos_param);
    const bool bvlos = _bvlos_topic || _bvlos_param;
    const double age_s = _traffic_rx == std::chrono::steady_clock::time_point{} ? -1.0 :
      std::chrono::duration<double>(std::chrono::steady_clock::now() - _traffic_rx).count();
    const std::string fail = drone_patrol::daa_arming_failure(
      bvlos, _nav_traff_avoid_known, _nav_traff_avoid, age_s, _surveillance_ok, _surveillance_problem);
    if (!fail.empty()) {
      reporter.armingCheckFailureExt(
        px4_ros2::events::ID("check_daa_health"),
        px4_ros2::events::Log::Error,
        fail.c_str());
    }
  }

  void tryRegister()
  {
    _register_timer->cancel();
    if (!drone_patrol::wait_for_fmu_or_shutdown(*this, 15s, _prefix)) {
      if (drone_patrol::stop_requested() || !rclcpp::ok()) {return;}   // stopping (fmu_wait.hpp)
      RCLCPP_WARN(get_logger(), "No FMU on prefix '%s' yet; retrying", _prefix.c_str());
      _register_timer->reset();
      return;
    }
    _mode = std::make_unique<PatrolMode>(*this, _p, _prefix);
    _executor = std::make_unique<PatrolExecutor>(*this, *_mode, _p, _prefix);
    _daa_checks = std::make_unique<px4_ros2::HealthAndArmingChecks>(
      *this, [this](px4_ros2::HealthAndArmingCheckReporter & r) {checkDaaArming(r);}, _prefix);
    _p.changed = [this]() {publishStatus();};
    if (!_executor->doRegister() || !_daa_checks->doRegister("DAA")) {
      RCLCPP_ERROR(get_logger(), "Registration with PX4 failed; retrying in 5 s");
      _daa_checks.reset();
      _executor.reset();
      _mode.reset();
      _register_timer = create_wall_timer(5s, [this]() {tryRegister();});
      return;
    }
    _registered = true;
    _mode_watch.registered(mono());
    _daa_watch.registered(mono());
    _last_tick = mono();   // registering blocks this thread; that is not a stall
    _drop_reported = false;
    RCLCPP_INFO(get_logger(), "[%s] registered '%s' as nav_state %u + DAA arming check",
                _drone.c_str(), kModeName, _mode->id());
    publishStatus();
  }

  // PX4 may drop PATROL or the DAA check (registration_watch.hpp). Both are answered on this one thread, so PATROL's
  // drop means the same misses hit the DAA check, which PX4 removes outright: count it lost too.
  void watchRegistration()
  {
    const double t = mono();
    const double gap = t - _last_tick;
    _last_tick = t;
    if (!_registered) {return;}
    _daa_watch.ranAfter(gap);
    if (_mode_watch.lost()) {
      _daa_watch.markLost("DAA arming check dropped with the PATROL mode (" + _mode_watch.problem() + ")");
    }
    const bool lost = _mode_watch.lost() || _daa_watch.lost();
    const double status_age = _vehicle_status_t < 0.0 ? -1.0 : mono() - _vehicle_status_t;
    const auto action = drone_patrol::registration_action(lost, _armed, status_age);
    if (action == drone_patrol::RegistrationAction::None) {return;}
    const std::string why = registrationProblem();
    if (!_drop_reported) {
      _drop_reported = true;
      RCLCPP_ERROR(get_logger(), "[%s] CRITICAL: %s%s", _drone.c_str(), why.c_str(),
                   action == drone_patrol::RegistrationAction::Alert ? " (armed: registering again after disarm)" : "");
      publishStatus();
    }
    if (action != drone_patrol::RegistrationAction::Reregister) {return;}
    // Disarmed: unregister what is left, then register again after PX4 has handled that (kReregisterDelayS).
    RCLCPP_WARN(get_logger(), "[%s] disarmed: registering PATROL and the DAA arming check again", _drone.c_str());
    _registered = false;
    _mode_watch.unregistered();
    _daa_watch.unregistered();
    _daa_checks.reset();
    _executor.reset();
    _mode.reset();
    publishStatus();
    _register_timer->cancel();
    _register_timer = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(drone_patrol::kReregisterDelayS * 1000.0)), [this]() {tryRegister();});
  }

  // The DAA check's problem first (it names PATROL's when that took it along): drone_core's BVLOS rule reads it.
  std::string registrationProblem() const
  {
    const std::string d = _daa_watch.problem();
    return d.empty() ? _mode_watch.problem() : d;
  }

  void onPlan(const PatrolPlan & plan)
  {
    if (_executor && _executor->isInCharge() && _p.running) {
      RCLCPP_WARN(get_logger(), "Plan %u received while PATROL is running; replacing", plan.plan_seq);
    }
    _p.plan = plan;
    _p.plan_valid = !plan.points.empty();
    _p.current = plan.start_item;
    const bool in_charge = _executor && _executor->isInCharge();
    _p.running = in_charge;
    _p.finished = false;
    _p.failed = false;
    _p.reason.clear();
    _p.state = in_charge ? "PATROL" : "IDLE";
    RCLCPP_INFO(get_logger(), "Plan seq %u mission %u: %zu points from item %u, %.1f m/s", plan.plan_seq,
                plan.mission_id, plan.points.size(), plan.start_item, plan.cruise_speed);
    publishStatus();
  }

  void publishStatus()
  {
    PatrolStatus s;
    s.stamp = now();
    s.drone = _drone;
    s.registered = _registered && _mode_watch.inForce();
    s.daa_check_registered = _registered && _daa_watch.inForce();
    s.registration_problem = registrationProblem();
    s.mode_name = kModeName;
    s.nav_state = _registered ? _mode->id() : 0;
    s.mission_id = _p.plan.mission_id;
    s.plan_seq = _p.plan.plan_seq;
    s.plan_valid = _p.plan_valid;
    s.state = _p.state;
    s.mission_running = _p.running;
    s.mission_finished = _p.finished;
    s.mission_failed = _p.failed;
    s.failure_reason = _p.reason;
    s.current_item = _p.current;
    s.total_items = _p.total();
    _status_pub->publish(s);
  }

  std::string _drone, _prefix;
  Progress _p;
  bool _registered{false};
  drone_patrol::RegistrationWatch _mode_watch{"PATROL mode"};
  drone_patrol::RegistrationWatch _daa_watch{"DAA arming check"};
  bool _drop_reported{false};
  double _last_tick{0.0};
  bool _armed{false};
  double _vehicle_status_t{-1.0};
  bool _bvlos_param{false}, _bvlos_topic{false};
  bool _nav_traff_avoid_known{false};
  int _nav_traff_avoid{1};
  bool _surveillance_ok{false};
  std::string _surveillance_problem{"traffic status missing"};
  std::chrono::steady_clock::time_point _traffic_rx{};
  std::unique_ptr<PatrolMode> _mode;
  std::unique_ptr<PatrolExecutor> _executor;
  std::unique_ptr<px4_ros2::HealthAndArmingChecks> _daa_checks;
  rclcpp::Publisher<PatrolStatus>::SharedPtr _status_pub;
  rclcpp::Subscription<PatrolPlan>::SharedPtr _plan_sub;
  rclcpp::Subscription<drone_interfaces::msg::TrafficStatus>::SharedPtr _traffic_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr _caps_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr _bvlos_sub;
  rclcpp::Subscription<px4_msgs::msg::ArmingCheckRequest>::SharedPtr _request_sub;
  rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr _failsafe_sub;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _vehicle_status_sub;
  rclcpp::TimerBase::SharedPtr _status_timer, _register_timer;
};

int main(int argc, char * argv[])
{
  drone_patrol::block_stop_signals();
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  return drone_patrol::spin_until_stop_signal(std::make_shared<PatrolNode>());   // unregisters from PX4 on SIGTERM
}
