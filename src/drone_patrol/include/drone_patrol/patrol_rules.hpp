// Pure decision rules of the PATROL executor and onboard DAA arming check (unit-tested in test/test_patrol_rules.cpp).
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>

namespace drone_patrol {

// PX4's land detector input (vehicle_land_detected) counts as stale after this long; same rule as drone_core's
// DroneState::LANDED_STATE_STALE_NS (PX4 publishes it on every change and at least once a second,
// LandDetector.cpp:144-170).
constexpr double kLandedStaleS = 3.0;

// TrafficStatus (published at 4 Hz by traffic_bridge) counts as stale after 1.5 s.
constexpr double kTrafficStatusStaleS = 1.5;

// Executor start: take off first? From PX4's land detector when its input is fresh (in_air_age_s >= 0 and
// <= kLandedStaleS); otherwise from drone_core's plan, which carries a finite takeoff altitude only when
// drone_core saw the vehicle on the ground (drone_core refuses START while the landed state is unknown).
inline bool should_take_off(double in_air_age_s, bool in_air, float takeoff_altitude_amsl)
{
  if (in_air_age_s >= 0.0 && in_air_age_s <= kLandedStaleS) {return !in_air;}
  return std::isfinite(takeoff_altitude_amsl);
}

// Horizontal speed PX4 flies a leg at (m/s): drone_core's effective_cruise_speed (requested speed limited by PX4's
// MPC_XY_CRUISE, GotoControl.cpp:166-172) when set, else the requested cruise_speed, else 5 m/s.
inline float flown_speed(float cruise_speed, float effective_cruise_speed)
{
  if (effective_cruise_speed > 0.1f) {return effective_cruise_speed;}
  return cruise_speed > 0.1f ? cruise_speed : 5.0f;
}

// Leg timeout (s): max(leg / speed + 10, 5) * multiplier (2 when unset). No upper cap: a long leg at a slow PX4
// cruise speed needs its full flight time.
inline double leg_timeout_s(double leg_m, float speed_mps, float multiplier)
{
  const double speed = speed_mps > 0.1f ? speed_mps : 5.0;
  const double mult = multiplier > 0.f ? multiplier : 2.0;
  return std::max(leg_m / speed + 10.0, 5.0) * mult;
}

// Extract integer NAV_TRAFF_AVOID from /<drone>/capabilities JSON ("px4_params":{"...","NAV_TRAFF_AVOID":1,...}).
// Returns false if px4_params is null/absent or NAV_TRAFF_AVOID is not a finite integer.
inline bool extract_nav_traff_avoid(const std::string & caps_json, int & out_value)
{
  const std::string pkey = "\"px4_params\"";
  const auto ppos = caps_json.find(pkey);
  if (ppos == std::string::npos) {return false;}
  auto brace = caps_json.find_first_not_of(" \t\r\n:", ppos + pkey.size());
  if (brace == std::string::npos || caps_json[brace] != '{') {return false;}
  const auto close = caps_json.find('}', brace + 1);
  if (close == std::string::npos) {return false;}

  const std::string sub = caps_json.substr(brace, close - brace + 1);
  const std::string key = "\"NAV_TRAFF_AVOID\"";
  const auto kpos = sub.find(key);
  if (kpos == std::string::npos) {return false;}
  auto vpos = sub.find(':', kpos + key.size());
  if (vpos == std::string::npos) {return false;}
  ++vpos;
  while (vpos < sub.size() && std::isspace(static_cast<unsigned char>(sub[vpos]))) {++vpos;}
  if (vpos >= sub.size() || (!std::isdigit(static_cast<unsigned char>(sub[vpos])) && sub[vpos] != '-')) {
    return false;
  }
  char * endp = nullptr;
  const double dv = std::strtod(sub.c_str() + vpos, &endp);
  if (endp == sub.c_str() + vpos || !std::isfinite(dv) || std::floor(dv) != dv) {return false;}
  out_value = static_cast<int>(dv);
  return true;
}

// Onboard PX4-visible DAA arming check: returns "" when arming is allowed, else "DAA: <reason>".
// - Blocks arming in ALL modes whenever PX4's own navigator traffic action is active (NAV_TRAFF_AVOID >= 2:
//   two traffic authorities).
// - In BVLOS mode, also requires NAV_TRAFF_AVOID == 1 (warn-only) and a fresh, healthy onboard TrafficStatus.
inline std::string daa_arming_failure(
  bool bvlos_mode,
  bool nav_traff_avoid_known,
  int nav_traff_avoid,
  double traffic_status_age_s,
  bool surveillance_ok,
  const std::string & surveillance_problem)
{
  if (nav_traff_avoid_known && nav_traff_avoid >= 2) {
    return "DAA: two traffic authorities (NAV_TRAFF_AVOID=" + std::to_string(nav_traff_avoid) +
           ", expected 1 warn-only)";
  }
  if (bvlos_mode) {
    if (nav_traff_avoid_known && nav_traff_avoid != 1) {
      return "DAA: NAV_TRAFF_AVOID=" + std::to_string(nav_traff_avoid) + " (expected 1 warn-only)";
    }
    if (traffic_status_age_s < 0.0) {
      return "DAA: traffic status missing";
    }
    if (traffic_status_age_s > kTrafficStatusStaleS) {
      return "DAA: traffic status stale";
    }
    if (!surveillance_ok) {
      return "DAA: " + (surveillance_problem.empty() ? std::string("surveillance unhealthy") : surveillance_problem);
    }
  }
  return "";
}

// After the last leg the executor hands the drone to PX4 Return. The onboard landing-spot check takes over during
// Return's pause above the pad (a mode switch, so the executor's rtl() step ends "Deactivated"); an RTL that lands
// without it reports Success on PX4 v1.18 (rtl_direct.cpp:121; v1.15.4 never reported it and the step ended
// Deactivated at disarm). The patrol itself is complete then; only an RTL that PX4 refused is not.
inline bool final_return_completes_patrol(bool success, bool deactivated) {return success || deactivated;}

constexpr const char * kReturnHandedOver = "landing handed to the landing-spot check";

}  // namespace drone_patrol
