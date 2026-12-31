// drone_patrol: "PATROL" PX4 external mode + mode executor for one drone.
//
// Built on px4-ros2-interface-lib release/1.18 (6ec43c2), PX4 v1.18.0, px4_msgs 1.18.0.
//  - Mode: ModeBase (lib components/mode.hpp:74) flying drone_core's plan with MulticopterGotoSetpointType
//    (lib control/setpoint_types/multicopter/goto.hpp:44-47; PX4 msg/versioned/GotoSetpoint.msg max_horizontal_speed).
//  - Executor: ModeExecutorBase (lib components/mode_executor.hpp:51). PX4 hands the executor control when its
//    owned mode is selected and the vehicle is armed (lib src/components/mode_executor.cpp:266-299).
//    Airborne: straight to PATROL. Landed: takeoff (NAV_TAKEOFF, param7 AMSL: mode_executor.cpp:170-182) first.
//    PATROL declares global_position and home_position mode requirements matching AUTO_RTL (PX4 v1.18
//    mode_requirements.cpp:133-148) so missing/lost GPS or Home is caught immediately rather than at the final Return.
//    End: RTL / LAND item -> rtl()/land() -> disarm -> DONE; waypoint-only -> Hold -> DONE. Non-failsafe handover
//    during final Return (e.g. drone_landing LZ_CHECK) completes the patrol; a PX4 failsafe reports DEACTIVATED and
//    latches so any PX4 failsafe-recovery reactivation switches straight to Hold instead of resuming a dead plan; a
//    refused/failed Return, Land, or Hold marks FAILED and steps down PX4's fallback ladder (Land -> Descend).
//  - Topics: plan in (/<drone>/patrol/plan), status out (/<drone>/patrol/status, 5 Hz heartbeat).
//  - DAA arming check: drone_patrol/daa_arming_check.hpp, on its own thread. drone_landing registers a second one, so
//    PX4 keeps one while this process stalls or registers again.
//  - PX4 drops a registration whose replies stop for ~1.2 s and tells only the next arming check request's
//    valid_registrations_mask (drone_patrol/registration_watch.hpp).
//    The node watches PATROL (failsafe_flags) and reports a drop in PatrolStatus within 0.2 s, and registers PATROL
//    again once PX4 says disarmed; the DAA check registers itself again at once. A drop stays reported (drone_core
//    and the fleet API alert on it; in BVLOS mode drone_core treats a dropped DAA check like surveillance loss).
#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/components/message_compatibility_check.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <drone_interfaces/msg/patrol_plan.hpp>
#include <drone_interfaces/msg/patrol_status.hpp>
#include "drone_patrol/daa_arming_check.hpp"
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
  bool running{false}, finished{false}, failed{false}, deactivated_by_failsafe{false};
  std::string reason;
  uint16_t total() const {return static_cast<uint16_t>(plan.points.size());}
  bool endItem(uint16_t i) const
  {
    return i >= total() || plan.points[i].command == CMD_RTL || plan.points[i].command == CMD_LAND;
  }
  void applyPlan(const PatrolPlan & new_plan, bool in_charge)
  {
    const bool was_running = running;
    plan = new_plan;
    plan_valid = !new_plan.points.empty();
    current = new_plan.start_item;
    // While holding via scheduleMode(kModeIDLoiter), isInCharge() stays true with running == false. Keep running false
    // until callOnActivate() so mode_executor.cpp:297's callOnDeactivate(Other) right before callOnActivate() does not
    // emit a spurious DEACTIVATED ("mode changed") on the brand-new plan_seq.
    running = in_charge && was_running;
    finished = false;
    failed = false;
    deactivated_by_failsafe = false;
    reason.clear();
    state = running ? "PATROL" : "IDLE";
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
  : ModeBase(node, Settings{kModeName}, prefix), _p(p)
  {
    // The node runs its own FMU wait and message check before each attempt (PatrolNode::tryRegister).
    setSkipMessageCompatibilityCheck();
    // The lib's 4 s watchdog shuts the whole process down once PX4 stops asking or flags PATROL invalid (lib
    // health_and_arming_checks.cpp:50-60, :86-101), which would also take down the DAA check. PX4 dropping PATROL
    // is handled by registration_watch.hpp: reported, and PATROL registered again once disarmed.
    disableWatchdogTimer();
    // Match AUTO_RTL's GPS and Home requirements (PX4 v1.18 mode_requirements.cpp:133-148) so PX4 catches missing or
    // lost GPS/Home before or during PATROL instead of refusing the final Return after the patrol legs finish.
    modeRequirements().global_position = true;
    modeRequirements().home_position = true;
    _goto = std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
    _pos = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
    _att = std::make_shared<px4_ros2::OdometryAttitude>(*this);
  }

  void onActivate() override
  {
    _result.reset();
    if (drone_patrol::can_activate_patrol(_p.plan_valid, _p.finished, _p.failed, _p.deactivated_by_failsafe)) {
      _p.state = "PATROL";
    }
    _leg_started = false;
    _first_leg = true;   // first leg after (re)activation: course from the current position
    RCLCPP_INFO(node().get_logger(), "PATROL active, item %u/%u", _p.current, _p.total());
  }
  void onDeactivate() override {_leg_started = false;}

  void updateSetpoint(float /*dt_s*/) override
  {
    if (!drone_patrol::can_activate_patrol(_p.plan_valid, _p.finished, _p.failed, _p.deactivated_by_failsafe)) {
      if (!_p.plan_valid) {_p.fail("PATROL selected without a plan");}
      complete(px4_ros2::Result::ModeFailureOther);
      return;
    }
    if (_p.endItem(_p.current)) {        // nothing (left) to fly: hand back to the executor
      complete(px4_ros2::Result::Success);
      return;
    }
    if (!_pos->positionXYValid() || !_pos->positionZValid()) {
      _p.fail("local position invalid during PATROL");
      complete(px4_ros2::Result::ModeFailureOther);
      return;
    }
    const auto & wp = _p.plan.points[_p.current];
    const Eigen::Vector3f target{wp.x, wp.y, wp.z};
    const Eigen::Vector3f pos = _pos->positionNed();
    const rclcpp::Time now = node().get_clock()->now();
    if (!_leg_started) {startLeg(pos, target, now);}

    // Nose along the course of the leg (set in startLeg), held while at the point; rate-limited turn.
    // MulticopterGotoSetpointType::update(position, heading, max_h, max_v, max_heading_rate)
    // (lib release/1.18 multicopter/goto.hpp:44-47).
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
        complete(px4_ros2::Result::Timeout);
      }
      return;
    }
    if ((now - _reached_at).seconds() < wp.hold_time) {return;}
    _p.current++;
    _leg_started = false;
    if (_p.changed) {_p.changed();}   // before completed(): the executor's RTL follows within ms
    if (_p.endItem(_p.current)) {
      RCLCPP_INFO(node().get_logger(), "PATROL legs complete at item %u", _p.current);
      complete(px4_ros2::Result::Success);
    }
  }

private:
  // The first result of an activation, sent again on every later call. release/1.18 completed() publishes on every
  // call (lib mode.cpp:326-340; 1.4.0 ignored repeats), and after a Success this mode's next cycle would otherwise
  // report "finished" as ModeFailureOther.
  void complete(px4_ros2::Result r)
  {
    if (!_result) {_result = r;}
    completed(*_result);
  }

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
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _pos;
  std::optional<px4_ros2::Result> _result;
  bool _leg_started{false}, _reached{false};
  rclcpp::Time _leg_start, _reached_at;
  double _leg_timeout_s{60.0};
};

class PatrolExecutor : public px4_ros2::ModeExecutorBase
{
public:
  PatrolExecutor(rclcpp::Node & node, PatrolMode & mode, Progress & p, const std::string & prefix)
  : ModeExecutorBase(Settings{}, mode), _node(node), _p(p)
  {
    setSkipMessageCompatibilityCheck();   // checked by PatrolNode::tryRegister before each attempt
    // PX4's land detector, bridged by PX4 v1.18 (dds_topics.yaml:61-63).
    _land_sub = node.create_subscription<px4_msgs::msg::VehicleLandDetected>(
      prefix + "fmu/out/vehicle_land_detected" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLandDetected>(),
      rclcpp::QoS(1).best_effort(),
      [this](px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
        _in_air = !msg->landed;
        _in_air_rx = std::chrono::steady_clock::now();
      });
  }

  void resetFinalStep() {_final_step = FinalStep::None;}

  void onActivate() override
  {
    _final_step = FinalStep::None;
    if (!drone_patrol::can_activate_patrol(_p.plan_valid, _p.finished, _p.failed, _p.deactivated_by_failsafe)) {
      if (!_p.plan_valid) {
        _p.fail("PATROL selected without a plan");
      } else if (_p.deactivated_by_failsafe) {
        RCLCPP_WARN(_node.get_logger(),
                    "Executor: refusing to resume PATROL after PX4 failsafe at item %u; switching to Hold",
                    _p.current);
        _p.state = "HOLD";
        if (_p.changed) {_p.changed();}
      }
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
      if (_p.changed) {_p.changed();}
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
    const FinalStep step = _final_step;
    _final_step = FinalStep::None;
    const bool failsafe = reason == DeactivateReason::FailsafeActivated;
    if (failsafe && _p.plan_valid && !_p.finished) {
      _p.deactivated_by_failsafe = true;
    }
    if (!_p.running) {return;}

    if (step == FinalStep::Rtl) {
      if (drone_patrol::classify_final_return(false, true, failsafe) ==
          drone_patrol::FinalReturnOutcome::HandedOver) {
        _p.running = false;
        _p.finished = true;
        _p.state = "DONE";
        _p.reason = drone_patrol::kReturnHandedOver;
        RCLCPP_INFO(_node.get_logger(), "Executor: %s", drone_patrol::kReturnHandedOver);
        if (_p.changed) {_p.changed();}
        return;
      }
    } else if (step == FinalStep::WaitingDisarm && !failsafe && !isArmed()) {
      // ModeExecutorBase (ActivateOnlyWhenArmed) deactivates on the VehicleStatus that flips arming_state to DISARMED
      // before WaitForVehicleStatusCondition::update() runs (lib mode_executor.cpp:271-288, :322).
      _p.running = false;
      _p.finished = true;
      _p.state = "DONE";
      if (_p.changed) {_p.changed();}
      return;
    }

    _p.running = false;
    _p.finished = false;
    _p.state = "DEACTIVATED";
    _p.reason = failsafe ? "PX4 failsafe" : "mode changed";
    RCLCPP_WARN(_node.get_logger(), "Executor deactivated (%s) at item %u", _p.reason.c_str(), _p.current);
    if (_p.changed) {_p.changed();}
  }

private:
  enum class FinalStep { None, Rtl, Land, WaitingDisarm };

  void runPatrol()
  {
    _p.state = "PATROL";
    if (_p.changed) {_p.changed();}
    scheduleMode(ownedMode().id(), [this](px4_ros2::Result r) {
        if (r != px4_ros2::Result::Success) {return onStepFailed("PATROL", r);}
        finish();
      });
  }

  void finish()
  {
    const uint16_t cmd = _p.current < _p.total() ? _p.plan.points[_p.current].command : CMD_WAYPOINT;
    if (cmd == CMD_RTL) {
      _final_step = FinalStep::Rtl;
      _p.state = "RTL";
      if (_p.changed) {_p.changed();}
      rtl([this](px4_ros2::Result r) {
          if (r == px4_ros2::Result::Deactivated) {return;}   // handled in onDeactivate(reason)
          _final_step = FinalStep::None;
          if (drone_patrol::classify_final_return(r == px4_ros2::Result::Success, false, false) ==
              drone_patrol::FinalReturnOutcome::WaitDisarm) {
            return awaitFinalDisarm();
          }
          _p.fail(std::string("RTL failed: ") + px4_ros2::resultToString(r));
          RCLCPP_ERROR(_node.get_logger(), "Executor: %s; falling back to Land", _p.reason.c_str());
          fallbackToLand();
        });
    } else if (cmd == CMD_LAND) {
      _final_step = FinalStep::Land;
      _p.state = "LAND";
      if (_p.changed) {_p.changed();}
      land([this](px4_ros2::Result r) {
          if (r == px4_ros2::Result::Deactivated) {return;}   // handled in onDeactivate(reason)
          _final_step = FinalStep::None;
          if (r == px4_ros2::Result::Success) {
            return awaitFinalDisarm();
          }
          _p.fail(std::string("LAND failed: ") + px4_ros2::resultToString(r));
          RCLCPP_ERROR(_node.get_logger(), "Executor: %s; falling back to Descend", _p.reason.c_str());
          fallbackToDescend();
        });
    } else {
      hold();
      if (!_p.failed && _p.running) {
        _p.running = false;
        _p.finished = true;
        _p.state = "DONE";
        if (_p.changed) {_p.changed();}
      }
    }
  }

  void awaitFinalDisarm()
  {
    _final_step = FinalStep::WaitingDisarm;
    waitUntilDisarmed([this](px4_ros2::Result r) {
        if (r == px4_ros2::Result::Deactivated) {return;}   // handled in onDeactivate(reason)
        _final_step = FinalStep::None;
        if (r == px4_ros2::Result::Success) {
          _p.running = false;
          _p.finished = true;
          _p.state = "DONE";
          if (_p.changed) {_p.changed();}
          return;
        }
        _p.fail(std::string("disarm wait failed: ") + px4_ros2::resultToString(r));
      });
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
    scheduleMode(px4_ros2::ModeBase::kModeIDLoiter, [this](px4_ros2::Result r) {
        if (r == px4_ros2::Result::Success || r == px4_ros2::Result::Deactivated) {return;}
        if (_p.running && !_p.failed) {
          _p.fail(std::string("Hold failed: ") + px4_ros2::resultToString(r));
        }
        RCLCPP_ERROR(_node.get_logger(), "Executor: Hold failed (%s); falling back to Land",
                     px4_ros2::resultToString(r));
        fallbackToLand();
      });
  }

  // PX4 failsafe fallback ladder (PX4 v1.18 failsafe/framework.cpp:584-610; mode_requirements.cpp:154-188):
  // Land needs local_alt + local_position_relaxed (no GPS or Home); Descend needs only attitude + angular_velocity.
  void fallbackToLand()
  {
    land([this](px4_ros2::Result r) {
        if (r == px4_ros2::Result::Success || r == px4_ros2::Result::Deactivated) {return;}
        RCLCPP_ERROR(_node.get_logger(), "Executor: fallback Land failed (%s); falling back to Descend",
                     px4_ros2::resultToString(r));
        fallbackToDescend();
      });
  }

  void fallbackToDescend()
  {
    scheduleMode(px4_ros2::ModeBase::kModeIDDescend, [this](px4_ros2::Result r) {
        if (r == px4_ros2::Result::Success || r == px4_ros2::Result::Deactivated) {return;}
        RCLCPP_ERROR(_node.get_logger(), "Executor: fallback Descend failed (%s)", px4_ros2::resultToString(r));
      });
  }

  rclcpp::Node & _node;
  Progress & _p;
  FinalStep _final_step{FinalStep::None};
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr _land_sub;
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
    declare_parameter<bool>("bvlos_mode", false);   // read by the DAA check (with drone_core's /<drone>/bvlos_mode)
    std::string ns = declare_parameter<std::string>("px4_namespace", "/fmu/");   // same param as drone_core
    // lib topics are prefix + "fmu/..." (e.g. lib control/setpoint_types/direct_actuators.cpp:16)
    _prefix = ns.size() >= 4 && ns.compare(ns.size() - 4, 4, "fmu/") == 0 ? ns.substr(0, ns.size() - 4) : ns;
    if (_prefix.empty()) {_prefix = "/";}

    _status_pub = create_publisher<PatrolStatus>("/" + _drone + "/patrol/status", rclcpp::QoS(10).reliable());
    _plan_sub = create_subscription<PatrolPlan>("/" + _drone + "/patrol/plan",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](PatrolPlan::SharedPtr msg) {onPlan(*msg);});
    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _daa = std::make_unique<drone_patrol::DaaArmingCheck>(*this, _drone, _prefix, "DAA_PATROL");
    _failsafe_sub = create_subscription<px4_msgs::msg::FailsafeFlags>(_prefix + "fmu/out/failsafe_flags" + px4_ros2::getMessageNameVersion<px4_msgs::msg::FailsafeFlags>(), px4_qos,
        [this](px4_msgs::msg::FailsafeFlags::SharedPtr m) {
          if (_registered) {_mode_watch.px4Flag(drone_patrol::px4_mode_missing(m->mode_req_other, _mode->id()), mono());}
        });
    _vehicle_status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(_prefix + "fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(),
        px4_qos,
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
    _p.changed = [this]() {publishStatus();};
    bool ok = false;
    try {
      // The lib caches its own check's result once per process (mode.cpp:414-420): run it on every attempt.
      ok = px4_ros2::messageCompatibilityCheck(*this, {ALL_PX4_ROS2_MESSAGES}, _prefix) && _executor->doRegister();
    } catch (const std::exception & e) {   // release/1.18 throws when PX4 doesn't confirm a setpoint type (mode.cpp:281)
      RCLCPP_ERROR(get_logger(), "Registration with PX4 threw: %s", e.what());
    }
    if (!ok) {
      RCLCPP_ERROR(get_logger(), "Registration with PX4 failed; retrying in 5 s");
      _executor.reset();
      _mode.reset();
      _register_timer = create_wall_timer(5s, [this]() {tryRegister();});
      return;
    }
    _registered = true;
    _mode_watch.registered(mono());
    _drop_reported = false;
    RCLCPP_INFO(get_logger(), "[%s] registered '%s' as nav_state %u",
                _drone.c_str(), kModeName, _mode->id());
    publishStatus();
  }

  // PX4 may drop PATROL (registration_watch.hpp): report it, register it again once disarmed. The DAA check, on its
  // own thread, is watched and registered again by DaaArmingCheck.
  void watchRegistration()
  {
    if (!_registered) {return;}
    const double status_age = _vehicle_status_t < 0.0 ? -1.0 : mono() - _vehicle_status_t;
    const auto action = drone_patrol::registration_action(_mode_watch.lost(), _armed, status_age);
    if (action == drone_patrol::RegistrationAction::None) {return;}
    if (!_drop_reported) {
      _drop_reported = true;
      RCLCPP_ERROR(get_logger(), "[%s] CRITICAL: %s%s", _drone.c_str(), _mode_watch.problem().c_str(),
                   action == drone_patrol::RegistrationAction::Alert ? " (armed: registering again after disarm)" : "");
      publishStatus();
    }
    if (action != drone_patrol::RegistrationAction::Reregister) {return;}
    // Disarmed: unregister what is left, then register again after PX4 has handled that (kReregisterDelayS).
    RCLCPP_WARN(get_logger(), "[%s] disarmed: registering PATROL again", _drone.c_str());
    _registered = false;
    _mode_watch.unregistered();
    _executor.reset();
    _mode.reset();
    publishStatus();
    _register_timer->cancel();
    _register_timer = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(drone_patrol::kReregisterDelayS * 1000.0)), [this]() {tryRegister();});
  }

  // The DAA check's problem first: drone_core's BVLOS rule reads it.
  std::string registrationProblem(const drone_patrol::DaaArmingCheck::State & daa) const
  {
    return daa.problem.empty() ? _mode_watch.problem() : daa.problem;
  }

  void onPlan(const PatrolPlan & plan)
  {
    const bool in_charge = _executor && _executor->isInCharge();
    if (in_charge && _p.running) {
      RCLCPP_WARN(get_logger(), "Plan %u received while PATROL is running; replacing", plan.plan_seq);
    }
    if (_executor) {_executor->resetFinalStep();}
    _p.applyPlan(plan, in_charge);
    RCLCPP_INFO(get_logger(), "Plan seq %u mission %u: %zu points from item %u, %.1f m/s", plan.plan_seq,
                plan.mission_id, plan.points.size(), plan.start_item, plan.cruise_speed);
    publishStatus();
  }

  void publishStatus()
  {
    PatrolStatus s;
    s.stamp = now();
    s.drone = _drone;
    const auto daa = _daa->state();
    s.registered = _registered && _mode_watch.inForce();
    s.daa_check_registered = daa.in_force;
    s.registration_problem = registrationProblem(daa);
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
  bool _drop_reported{false};
  bool _armed{false};
  double _vehicle_status_t{-1.0};
  std::unique_ptr<PatrolMode> _mode;
  std::unique_ptr<PatrolExecutor> _executor;
  std::unique_ptr<drone_patrol::DaaArmingCheck> _daa;
  rclcpp::Publisher<PatrolStatus>::SharedPtr _status_pub;
  rclcpp::Subscription<PatrolPlan>::SharedPtr _plan_sub;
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
