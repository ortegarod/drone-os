// drone_landing: onboard landing-spot check, "LZ_CHECK" PX4 external mode + the watcher that engages it.
//
// Built on px4-ros2-interface-lib release/1.18, PX4 v1.18.0. PX4 RTL stays in charge (cone, pad choice, failsafes). Every
// Return pauses RTL_DESCEND_ALT above the pad's ground for RTL_LAND_DELAY s (both pinned in the release manifest).
// When the watcher sees that pause (nav_state AUTO_RTL, over a pad, in the descend band, not moving vertically) it
// switches PX4 to LZ_CHECK (VEHICLE_CMD_SET_NAV_STATE: a user takeover that sticks even in a datalink-loss Return,
// commander/failsafe/framework.cpp:476-496). LZ_CHECK looks at the pad from a standoff, then lands (Land is
// link-exempt) or diverts to the next clear pad, or holds over the last one and alerts.
// If this node dies, PX4 flags the mode unresponsive within ~1 s and falls back to RTL, which flies back over the
// pad, pauses RTL_LAND_DELAY again and lands unchecked (failsafe.cpp:616-620, rtl_direct.cpp:73-81).
// LZ_CHECK never replaces RTL or Land and prevents arming while selected.
// PX4 also drops LZ_CHECK after ~1 s without replies (a stalled node) and tells nobody; the node sees it in
// failsafe_flags (drone_patrol/registration_watch.hpp), reports it in LzStatus and registers again once disarmed.
//
// In : <ns>out/vehicle_status, vehicle_local_position, home_position, vehicle_land_detected, failsafe_flags (PX4
//      v1.18 topic names with their _v<N> version suffix); /<drone>/landing_pads (fence loader), /<drone>/lz_assessment (lz_assessor),
//      /<drone>/px4_companion_status (live RTL_DESCEND_ALT).
// Also registers the second onboard DAA arming check (drone_patrol/daa_arming_check.hpp; drone_patrol has the first),
// so PX4 keeps refusing arming on a DAA failure while drone_patrol stalls or registers again. Reads /<drone>/traffic/status,
// /<drone>/capabilities, /<drone>/bvlos_mode and the bool parameter bvlos_mode, as drone_patrol does.
// Out: /<drone>/lz_status (2 Hz + on change), <ns>in/vehicle_command (mode switches).
// Srv: /<drone>/lz_command (land now, divert to a pad, cancel), accepted only while the check runs.
#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/message_compatibility_check.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/home_position.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <drone_interfaces/msg/landing_pads.hpp>
#include <drone_interfaces/msg/lz_assessment.hpp>
#include <drone_interfaces/msg/lz_status.hpp>
#include <drone_interfaces/srv/lz_command.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Core>
#include "drone_landing/lz_logic.hpp"
#include "drone_patrol/daa_arming_check.hpp"
#include "drone_patrol/fmu_wait.hpp"
#include "drone_patrol/graceful_stop.hpp"
#include "drone_patrol/registration_watch.hpp"

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>

using namespace std::chrono_literals;
using drone_interfaces::msg::LandingPads;
using drone_interfaces::msg::LzAssessment;
using drone_interfaces::msg::LzStatus;
using drone_interfaces::srv::LzCommand;
namespace dl = drone_landing;

static const char * kModeName = "LZ_CHECK";
static constexpr double kLandedStaleS = 3.0;     // same rule as drone_core / drone_patrol
static constexpr double kParamStaleS = 30.0;     // companion probe publishes every 5 s
static constexpr double kAssessmentFreshS = 3.0; // lz_assessor publishes every frame and at 1 Hz
static constexpr double kEngageMaxAgeS = 3.0;    // the watcher's switch request is acted on within this
static constexpr double kM_PER_DEG = 111320.0;

class LandingNode;

class LzCheckMode : public px4_ros2::ModeBase
{
public:
  LzCheckMode(rclcpp::Node & node, LandingNode & owner, const std::string & prefix);
  void onActivate() override;
  void onDeactivate() override;
  void updateSetpoint(float dt_s) override;

private:
  LandingNode & _owner;
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto;
};

class LandingNode : public rclcpp::Node
{
public:
  LandingNode()
  : Node("drone_landing")
  {
    _drone = declare_parameter<std::string>("drone_name", "drone1");
    declare_parameter<bool>("bvlos_mode", false);   // read by the DAA check, as drone_patrol's
    _ns = declare_parameter<std::string>("px4_namespace", "/fmu/");   // same param as drone_core
    _prefix = _ns.size() >= 4 && _ns.compare(_ns.size() - 4, 4, "fmu/") == 0 ? _ns.substr(0, _ns.size() - 4) : _ns;
    if (_prefix.empty()) {_prefix = "/";}
    dl::LzCheck::Config cc;
    cc.cam_pitch_deg = declare_parameter<double>("camera_pitch_deg", 45.0);
    cc.look_s = declare_parameter<double>("look_s", 5.0);
    _check = dl::LzCheck(cc);

    const auto px4_qos = rclcpp::QoS(1).best_effort();
    _daa = std::make_unique<drone_patrol::DaaArmingCheck>(*this, _drone, _prefix, "DAA_LANDING");
    _status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(_ns + "out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(), px4_qos,
        [this](px4_msgs::msg::VehicleStatus::SharedPtr m) {onVehicleStatus(*m);});
    _lpos_sub = create_subscription<px4_msgs::msg::VehicleLocalPosition>(_ns + "out/vehicle_local_position" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLocalPosition>(),
        px4_qos,
        [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr m) {_lpos = *m; _lpos_t = mono();});
    // PX4 publishes Home only when it changes (HomePosition.cpp:136-137) and the bridge keeps no sample for late
    // joiners (uxrce_dds_client/utilities.hpp:78-83): until PX4's topic says something, Home comes from
    // home_publisher's MAVLink copy on the unversioned out/home_position, as in drone_core (DroneState).
    _home_sub = create_subscription<px4_msgs::msg::HomePosition>(
        _ns + "out/home_position" + px4_ros2::getMessageNameVersion<px4_msgs::msg::HomePosition>(), px4_qos,
        [this](px4_msgs::msg::HomePosition::SharedPtr m) {_px4_home_seen = true; onHome(*m);});
    _home_fallback_sub = create_subscription<px4_msgs::msg::HomePosition>(_ns + "out/home_position", px4_qos,
        [this](px4_msgs::msg::HomePosition::SharedPtr m) {if (!_px4_home_seen) {onHome(*m);}});
    _land_sub = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        _ns + "out/vehicle_land_detected" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLandDetected>(),
        px4_qos, [this](px4_msgs::msg::VehicleLandDetected::SharedPtr m) {_in_air = !m->landed; _in_air_t = mono();});
    _failsafe_sub = create_subscription<px4_msgs::msg::FailsafeFlags>(_ns + "out/failsafe_flags" + px4_ros2::getMessageNameVersion<px4_msgs::msg::FailsafeFlags>(), px4_qos,
        [this](px4_msgs::msg::FailsafeFlags::SharedPtr m) {
          if (_registered) {_mode_watch.px4Flag(drone_patrol::px4_mode_missing(m->mode_req_other, _mode->id()), mono());}
        });
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    _pads_sub = create_subscription<LandingPads>("/" + _drone + "/landing_pads", latched,
        [this](LandingPads::SharedPtr m) {
          _pads = *m;
          rebuildSite();
          RCLCPP_INFO(get_logger(), "[%s] landing pads for fence %s: %zu pads, cruise floor %.1f m", _drone.c_str(),
          m->fence_hash.c_str(), m->pads.size(), m->cruise_floor_m);
        });
    _assess_sub = create_subscription<LzAssessment>("/" + _drone + "/lz_assessment", rclcpp::QoS(50),
        [this](LzAssessment::SharedPtr m) {onAssessment(*m);});
    _companion_sub = create_subscription<std_msgs::msg::String>("/" + _drone + "/px4_companion_status", latched,
        [this](std_msgs::msg::String::SharedPtr m) {onCompanion(m->data);});

    _cmd_pub = create_publisher<px4_msgs::msg::VehicleCommand>(_ns + "in/vehicle_command" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommand>(), rclcpp::QoS(10));
    _lz_status_pub = create_publisher<LzStatus>("/" + _drone + "/lz_status", rclcpp::QoS(10).reliable());
    _srv = create_service<LzCommand>("/" + _drone + "/lz_command",
        [this](const LzCommand::Request::SharedPtr req, LzCommand::Response::SharedPtr res) {onCommand(*req, *res);});

    _mode_watch.requirePx4Confirmation();
    _watch_timer = create_wall_timer(100ms, [this]() {watchRegistration(); watch();});
    _status_timer = create_wall_timer(500ms, [this]() {publishStatus();});
    _register_timer = create_wall_timer(1s, [this]() {tryRegister();});
    RCLCPP_INFO(get_logger(), "[%s] drone_landing up, PX4 topic prefix '%s'", _drone.c_str(), _prefix.c_str());
  }

  // ---- called by the mode ----
  void modeActivated()
  {
    // Only a fresh trigger over a pad of the current site starts a check (a switch PX4 refused earlier, then a
    // pilot selecting LZ_CHECK somewhere else, must not).
    const bool fresh_trigger = _engage_pad && mono() - _engage_t <= kEngageMaxAgeS && *_engage_pad < _site.pads.size();
    if (!fresh_trigger || !_site.valid || !samplePosition() ||
      dl::dist(_pos, _site.pads[*_engage_pad].pos) > dl::kPadCylinderM)
    {
      _engage_pad.reset();
      // Selected by hand, or the trigger went stale: nothing to check from here.
      RCLCPP_WARN(get_logger(), "[%s] %s selected without a pause above a landing pad: switching to Hold",
                  _drone.c_str(), kModeName);
      return;
    }
    _check.start(_site, *_engage_pad, input(), _watcher.approachFrom());
    _engage_pad.reset();
    logEvent();
  }

  void modeDeactivated()
  {
    // Our own Land request is what normally ends the mode (this callback can run before our vehicle_status copy
    // shows AUTO_LAND).
    _check.deactivated(_check.phase() == dl::Phase::Landing || _nav_state == dl::kNavAutoLand);
    logEvent();
  }

  void modeStep(px4_ros2::MulticopterGotoSetpointType & go)
  {
    if (!samplePosition()) {return;}   // no position: PX4's own mode requirement takes it out of LZ_CHECK
    const dl::Request req = _check.step(input());
    logEvent();
    const double t = mono();
    if (req == dl::Request::Land) {
      sendNavState(dl::kNavAutoLand);
    } else if (req == dl::Request::Hold || (!_check.active() && t - _hold_sent_t >= 1.0)) {
      // Cancelled, or LZ_CHECK selected without a check to run: hand over to PX4 Hold (retried every second).
      _hold_sent_t = t;
      sendNavState(dl::kNavAutoLoiter);
    }
    if (_check.active()) {_hold_sp = _check.setpoint();}
    const Eigen::Vector3f target{static_cast<float>(_home_x + _hold_sp.pos.n),
      static_cast<float>(_home_y + _hold_sp.pos.e), static_cast<float>(_home_z - _hold_sp.up)};
    std::optional<float> heading;
    if (_hold_sp.heading_rad) {
      // PX4 v1.18 turns the shortest way to it (HeadingSmoothing.cpp:36-62).
      heading = static_cast<float>(dl::wrapPi(*_hold_sp.heading_rad));
    }
    go.update(target, heading, 5.0f, 2.0f, 0.785f);
  }

  void rememberHoldPoint()
  {
    if (samplePosition()) {_hold_sp = dl::Setpoint{_pos, _up, std::nullopt};}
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
    _mode = std::make_unique<LzCheckMode>(*this, *this, _prefix);
    bool ok = false;
    try {
      // The lib caches its own check's result once per process (mode.cpp:414-420): run it on every attempt.
      ok = px4_ros2::messageCompatibilityCheck(*this, {ALL_PX4_ROS2_MESSAGES}, _prefix) && _mode->doRegister();
    } catch (const std::exception & e) {   // release/1.18 throws when PX4 doesn't confirm a setpoint type (mode.cpp:281)
      RCLCPP_ERROR(get_logger(), "Registration of %s threw: %s", kModeName, e.what());
    }
    if (!ok) {
      RCLCPP_ERROR(get_logger(), "Registration of %s with PX4 failed; retrying in 5 s", kModeName);
      _mode.reset();
      _register_timer = create_wall_timer(5s, [this]() {tryRegister();});
      return;
    }
    _registered = true;
    _mode_watch.registered(mono());
    _drop_reported = false;
    RCLCPP_INFO(get_logger(), "[%s] registered '%s' as nav_state %u", _drone.c_str(), kModeName, _mode->id());
    publishStatus();
  }

  // PX4 dropped LZ_CHECK (registration_watch.hpp): report it; register again once PX4 says disarmed.
  void watchRegistration()
  {
    _mode_watch.ran(mono());
    if (!_registered) {return;}
    const double status_age = _status_t < 0.0 ? -1.0 : mono() - _status_t;
    const auto action = drone_patrol::registration_action(_mode_watch.lost(), _armed, status_age);
    if (action == drone_patrol::RegistrationAction::None) {return;}
    if (!_drop_reported) {
      _drop_reported = true;
      RCLCPP_ERROR(get_logger(), "[%s] CRITICAL: %s%s", _drone.c_str(), _mode_watch.problem().c_str(),
                   action == drone_patrol::RegistrationAction::Alert ? " (armed: registering again after disarm)" : "");
      publishStatus();
    }
    if (action != drone_patrol::RegistrationAction::Reregister) {return;}
    RCLCPP_WARN(get_logger(), "[%s] disarmed: registering %s again", _drone.c_str(), kModeName);
    _registered = false;
    _mode_watch.unregistered();
    _mode.reset();
    publishStatus();
    _register_timer->cancel();
    _register_timer = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(drone_patrol::kReregisterDelayS * 1000.0)), [this]() {tryRegister();});
  }

  void onVehicleStatus(const px4_msgs::msg::VehicleStatus & m)
  {
    const bool was_armed = _armed;
    _nav_state = m.nav_state;
    _armed = m.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    _sys_id = m.system_id;
    _status_t = mono();
    if (was_armed && !_armed) {
      _watcher.forgetApproach();
      _engage_pad.reset();
      // After disarm PX4 may restore LZ_CHECK as the selected mode (UserModeIntention.cpp:72-91); it prevents arming,
      // so put the vehicle back in Hold for the next flight.
      if (_registered && _nav_state == _mode->id()) {sendNavState(dl::kNavAutoLoiter);}
    }
  }

  void onHome(const px4_msgs::msg::HomePosition & m)
  {
    const bool ok = m.valid_hpos && m.valid_lpos && m.valid_alt && std::isfinite(m.lat) && std::isfinite(m.lon) &&
      std::isfinite(m.x) && std::isfinite(m.y) && std::isfinite(m.z);
    if (!ok) {return;}   // stale or not set: Home doesn't move in flight, keep the last valid one
    const bool moved = std::fabs(m.lat - _home_lat) > 1e-7 || std::fabs(m.lon - _home_lon) > 1e-7;
    _home_lat = m.lat; _home_lon = m.lon;
    _home_x = m.x; _home_y = m.y; _home_z = m.z;
    _home_t = mono();
    if (moved) {rebuildSite();}
  }

  bool homeKnown() const {return _home_t > 0.0;}

  dl::NE toNe(double lat, double lon) const
  {
    return dl::NE{(lat - _home_lat) * kM_PER_DEG, (lon - _home_lon) * kM_PER_DEG * std::cos(_home_lat * dl::kPi / 180.0)};
  }

  // Pads and flight area in the live PX4 Home frame (Home moves with the landed vehicle).
  void rebuildSite()
  {
    dl::Site s;
    if (!_pads || _home_t < 0.0) {_site = s; return;}
    for (const auto & p : _pads->pads) {
      dl::Pad pad{p.id, p.name, p.is_home, p.is_home ? dl::NE{} : toNe(p.lat, p.lon), p.is_home ? 0.0 : p.alt_m};
      if (!std::isfinite(pad.ground)) {continue;}
      s.pads.push_back(pad);
    }
    s.floor = std::isfinite(_pads->cruise_floor_m) ? std::max(0.0f, _pads->cruise_floor_m) : 0.0;
    s.area.valid = _pads->fence_valid && _pads->inclusion.lat.size() >= 3 &&
      _pads->inclusion.lat.size() == _pads->inclusion.lon.size();
    if (s.area.valid) {
      for (size_t i = 0; i < _pads->inclusion.lat.size(); ++i) {
        s.area.inclusion.push_back(toNe(_pads->inclusion.lat[i], _pads->inclusion.lon[i]));
      }
      for (const auto & x : _pads->exclusions) {
        std::vector<dl::NE> poly;
        for (size_t i = 0; i < x.lat.size() && i < x.lon.size(); ++i) {poly.push_back(toNe(x.lat[i], x.lon[i]));}
        s.area.exclusions.push_back(poly);
      }
      s.area.max_up = _pads->max_altitude_m;
    }
    s.valid = !s.pads.empty() && s.pads.front().is_home;
    _site = s;
  }

  void onAssessment(const LzAssessment & m)
  {
    dl::Assessment a;
    a.occupied = m.occupied == LzAssessment::OCCUPIED_YES ? dl::Occupied::Yes :
      m.occupied == LzAssessment::OCCUPIED_NO ? dl::Occupied::No : dl::Occupied::Unknown;
    for (size_t i = 0; i < m.occupant_labels.size() && i < m.occupant_distances_m.size(); ++i) {
      a.occupants.emplace_back(m.occupant_labels[i], m.occupant_distances_m[i]);
    }
    a.frame_saw_spot = m.frame_saw_spot;
    // The assessor's frame age counts: an assessment of an old frame is as old as the frame.
    a.received_t = mono() - (std::isfinite(m.age_s) ? std::max(0.0f, m.age_s) : 0.0);
    _assessments[m.pad_id] = a;
  }

  void onCompanion(const std::string & raw)
  {
    try {
      const YAML::Node j = YAML::Load(raw);   // JSON is YAML (same parser drone_core uses for this topic)
      const YAML::Node v = j["px4_params"] ? j["px4_params"]["RTL_DESCEND_ALT"] : YAML::Node();
      if (v && v.IsScalar()) {
        const double d = v.as<double>();
        if (std::isfinite(d) && d >= 0.0) {_descend_alt = d; _descend_t = mono(); return;}
      }
    } catch (const std::exception &) {
    }
  }

  bool samplePosition()
  {
    if (!homeKnown() || mono() - _lpos_t > 1.0 || !_lpos.xy_valid || !_lpos.z_valid) {return false;}
    _pos = dl::NE{_lpos.x - _home_x, _lpos.y - _home_y};
    _up = _home_z - _lpos.z;
    _vz = _lpos.v_z_valid ? _lpos.vz : NAN;
    _heading = std::isfinite(_lpos.heading) ? _lpos.heading : NAN;
    return true;
  }

  dl::CheckInput input() const
  {
    dl::CheckInput in{mono(), _pos, _up, &_assessments};
    if (std::isfinite(_heading)) {in.heading_rad = _heading;}
    return in;
  }

  void watch()
  {
    if (!_registered || _check.active()) {return;}
    dl::VehicleSample s;
    s.t = mono();
    s.armed = _armed;
    s.nav_state = _nav_state;
    s.pos_valid = samplePosition();
    s.pos = _pos;
    s.up = _up;
    s.vz = _vz;
    if (s.t - _in_air_t <= kLandedStaleS) {s.in_air = _in_air;}
    const double descend = s.t - _descend_t <= kParamStaleS ? _descend_alt : -1.0;
    const auto pad = _watcher.update(s, _site, descend);
    if (!pad) {return;}
    _engage_pad = pad;
    _engage_t = s.t;
    RCLCPP_INFO(get_logger(), "[%s] Return paused %.1f m above %s: switching to %s", _drone.c_str(),
                _up - _site.pads[*pad].ground, _site.pads[*pad].name.c_str(), kModeName);
    sendNavState(_mode->id());
  }

  void sendNavState(uint8_t nav)
  {
    px4_msgs::msg::VehicleCommand c{};
    c.timestamp = 0;   // PX4 stamps it on receipt
    c.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;   // Commander.cpp:911-921
    c.param1 = static_cast<float>(nav);
    c.target_system = _sys_id;
    c.target_component = 1;
    c.source_system = _sys_id;
    c.source_component = 1;
    c.from_external = true;
    _cmd_pub->publish(c);
  }

  void onCommand(const LzCommand::Request & req, LzCommand::Response & res)
  {
    std::string why;
    const bool fresh = samplePosition();
    if (!fresh && _check.active()) {
      res.success = false;
      res.message = "position or Home unknown";
      return;
    }
    switch (req.command) {
      case LzCommand::Request::LAND_NOW: res.success = _check.landNow(input(), why); break;
      case LzCommand::Request::DIVERT_TO: res.success = _check.divertTo(req.pad_id, input(), why); break;
      case LzCommand::Request::CANCEL_CHECK: res.success = _check.cancel(why); break;
      default: res.success = false; why = "unknown command"; break;
    }
    res.message = why;
    RCLCPP_INFO(get_logger(), "[%s] lz_command %u%s%s: %s", _drone.c_str(), req.command,
                req.pad_id.empty() ? "" : " ", req.pad_id.c_str(), why.c_str());
    if (res.success && req.command == LzCommand::Request::LAND_NOW) {sendNavState(dl::kNavAutoLand);}
    if (res.success && req.command == LzCommand::Request::CANCEL_CHECK) {
      rememberHoldPoint();
      sendNavState(dl::kNavAutoLoiter);
    }
    logEvent();
  }

  void logEvent()
  {
    if (_check.eventSeq() == _logged_seq) {return;}
    _logged_seq = _check.eventSeq();
    if (_check.alert()) {
      RCLCPP_WARN(get_logger(), "[%s] %s", _drone.c_str(), _check.message().c_str());
    } else {
      RCLCPP_INFO(get_logger(), "[%s] %s", _drone.c_str(), _check.message().c_str());
    }
    publishStatus();
  }

  void publishStatus()
  {
    LzStatus s;
    s.stamp = now();
    s.drone = _drone;
    _mode_watch.ran(mono());   // after a stall: not "registered" until PX4's failsafe_flags confirm it
    s.registered = _registered && _mode_watch.inForce();
    s.registration_problem = _mode_watch.problem();
    s.nav_state = _registered ? _mode->id() : 0;
    const auto daa = _daa->state();
    s.daa_check_registered = daa.in_force;
    s.daa_check_problem = daa.problem;
    s.pads_valid = _site.valid;
    s.state = dl::phaseName(_check.phase());
    if (const dl::Pad * p = _check.pad()) {s.pad_id = p->id; s.pad_name = p->name;}
    s.outcome = _check.outcome();
    s.message = _check.message();
    s.occupants = _check.occupants();
    s.tried_pads = _check.tried();
    s.look_height_m = static_cast<float>(_check.lookHeight());
    s.event_seq = _check.eventSeq();
    s.alert = _check.alert();
    const double t = mono();
    for (const auto & [id, a] : _assessments) {
      if (t - a.received_t > kAssessmentFreshS || a.occupied == dl::Occupied::Unknown) {continue;}
      s.detector_ok = true;
      if (a.occupied != dl::Occupied::Yes) {continue;}
      const dl::Pad * p = _site.find(id);
      std::string text = (p ? p->name : id) + ":";
      for (const auto & o : a.occupants) {
        char b[64];
        std::snprintf(b, sizeof(b), " %s %.1f m,", o.first.c_str(), o.second);
        text += b;
      }
      if (text.back() == ',') {text.pop_back();}
      s.occupied_pads.push_back(id);
      s.occupied_text.push_back(text);
    }
    _lz_status_pub->publish(s);
  }

  std::string _drone, _ns, _prefix;
  std::unique_ptr<LzCheckMode> _mode;
  std::unique_ptr<drone_patrol::DaaArmingCheck> _daa;
  bool _registered{false};
  drone_patrol::RegistrationWatch _mode_watch{"LZ_CHECK mode"};
  bool _drop_reported{false};
  double _status_t{-1.0};
  dl::Watcher _watcher;
  dl::LzCheck _check;
  dl::Site _site;
  std::optional<LandingPads> _pads;
  std::map<std::string, dl::Assessment> _assessments;
  std::optional<size_t> _engage_pad;
  double _engage_t{-1e9};
  dl::Setpoint _hold_sp;
  double _hold_sent_t{0.0};
  uint32_t _logged_seq{0};

  uint8_t _nav_state{0};
  bool _armed{false};
  uint8_t _sys_id{1};
  px4_msgs::msg::VehicleLocalPosition _lpos{};
  double _lpos_t{-1e9};
  double _home_lat{0.0}, _home_lon{0.0};
  float _home_x{0.f}, _home_y{0.f}, _home_z{0.f};
  double _home_t{-1e9};
  bool _in_air{false};
  double _in_air_t{-1e9};
  double _descend_alt{-1.0}, _descend_t{-1e9};
  dl::NE _pos;
  double _up{0.0}, _vz{NAN}, _heading{NAN};

  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _status_sub;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _lpos_sub;
  rclcpp::Subscription<px4_msgs::msg::HomePosition>::SharedPtr _home_sub, _home_fallback_sub;
  bool _px4_home_seen{false};
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr _land_sub;
  rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr _failsafe_sub;
  rclcpp::Subscription<LandingPads>::SharedPtr _pads_sub;
  rclcpp::Subscription<LzAssessment>::SharedPtr _assess_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr _companion_sub;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr _cmd_pub;
  rclcpp::Publisher<LzStatus>::SharedPtr _lz_status_pub;
  rclcpp::Service<LzCommand>::SharedPtr _srv;
  rclcpp::TimerBase::SharedPtr _watch_timer, _status_timer, _register_timer;
};

LzCheckMode::LzCheckMode(rclcpp::Node & node, LandingNode & owner, const std::string & prefix)
: ModeBase(node, Settings{kModeName}, prefix), _owner(owner)
{
  // The node runs its own FMU wait and message check before each attempt (LandingNode::tryRegister).
  setSkipMessageCompatibilityCheck();
  // The lib's 4 s watchdog would shut the whole process down (and the DAA check with it) once PX4 stops asking or
  // flags LZ_CHECK invalid (lib health_and_arming_checks.cpp:50-60, :86-101); registration_watch.hpp handles a drop.
  disableWatchdogTimer();
  _goto = std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
  // Like PX4's own RTL and Land: selectable in flight, never armed into.
  modeRequirements().prevent_arming = true;
}

void LzCheckMode::onActivate()
{
  _owner.rememberHoldPoint();
  _owner.modeActivated();
}

void LzCheckMode::onDeactivate() {_owner.modeDeactivated();}

void LzCheckMode::updateSetpoint(float /*dt_s*/) {_owner.modeStep(*_goto);}

int main(int argc, char * argv[])
{
  drone_patrol::block_stop_signals();
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  return drone_patrol::spin_until_stop_signal(std::make_shared<LandingNode>());   // unregisters from PX4 on SIGTERM
}
