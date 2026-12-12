// Onboard landing-spot check: the watcher that sees PX4 RTL pausing above a pad, and the LZ_CHECK state machine
// (look from a standoff, land if clear, divert if occupied, hold if every pad is taken). No ROS in here: the node
// (src/landing_node.cpp) feeds it PX4 state and the onboard assessments; test/test_lz_logic.cpp covers it.
//
// Frame: north/east in metres from PX4 Home, heights ("up") in metres above Home ground. A pad's "ground" is its
// ground height relative to Home (rally alt_m, as PX4 RTL uses it: navigator/rtl.cpp:504-510 on v1.15.4).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace drone_landing {

// PX4 v1.15.4 vehicle_status.nav_state values used here (msg/VehicleStatus.msg).
constexpr uint8_t kNavAutoLoiter = 4;
constexpr uint8_t kNavAutoRtl = 5;
constexpr uint8_t kNavAutoLand = 18;

constexpr double kPi = 3.14159265358979323846;
constexpr double kPadCylinderM = 10.0;   // RTL_MIN_DIST / fleet_api PAD_RADIUS_M: "near a pad"
constexpr double kFenceMarginM = 3.0;    // fleet_api geofence MARGIN_M: targets this close to an edge are refused

struct NE
{
  double n{0.0}, e{0.0};
};

inline double dist(const NE & a, const NE & b) {return std::hypot(a.n - b.n, a.e - b.e);}

struct Pad
{
  std::string id, name;
  bool is_home{false};
  NE pos;               // from PX4 Home
  double ground{0.0};   // pad ground above Home ground (m)
};

struct FlightArea
{
  bool valid{false};                       // false: no flight area onboard, PX4 keeps only its cylinder
  std::vector<NE> inclusion;
  std::vector<std::vector<NE>> exclusions;
  double max_up{0.0};                      // ceiling above Home; 0 = unknown
};

struct Site
{
  bool valid{false};
  std::vector<Pad> pads;                   // pads[0] = Home
  FlightArea area;
  double floor{0.0};                       // above-tree cruise floor (m above a pad's ground)
  const Pad * find(const std::string & id) const
  {
    for (const auto & p : pads) {
      if (p.id == id) {return &p;}
    }
    return nullptr;
  }
};

// ---------------------------------------------------------------------------------------------------------------
// Geometry and the flight-area check (the same rules fleet_api applies to commanded points and legs).

inline bool insidePolygon(const NE & p, const std::vector<NE> & poly)
{
  bool hit = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const NE & a = poly[i];
    const NE & b = poly[j];
    if ((a.e > p.e) != (b.e > p.e) && p.n < (b.n - a.n) * (p.e - a.e) / (b.e - a.e) + a.n) {hit = !hit;}
  }
  return hit;
}

inline double edgeDistance(const NE & p, const std::vector<NE> & poly)
{
  double best = INFINITY;
  for (size_t i = 0; i < poly.size(); ++i) {
    const NE & a = poly[i];
    const NE & b = poly[(i + 1) % poly.size()];
    const double dn = b.n - a.n, de = b.e - a.e, L = dn * dn + de * de;
    const double t = L == 0.0 ? 0.0 : std::clamp(((p.n - a.n) * dn + (p.e - a.e) * de) / L, 0.0, 1.0);
    best = std::min(best, std::hypot(p.n - (a.n + t * dn), p.e - (a.e + t * de)));
  }
  return best;
}

// True when PX4's fence allows flying from `from` to `to` at height `up` (above Home) and stopping at `to`.
// Without a flight area only the height is unchecked too (PX4's own cylinder still applies).
inline bool fenceAllows(const FlightArea & area, const NE & from, const NE & to, double up)
{
  if (!area.valid || area.inclusion.size() < 3) {return true;}
  if (area.max_up > 0.0 && up > area.max_up) {return false;}
  if (!insidePolygon(to, area.inclusion) || edgeDistance(to, area.inclusion) < kFenceMarginM) {return false;}
  for (const auto & x : area.exclusions) {
    if (x.size() >= 3 && (insidePolygon(to, x) || edgeDistance(to, x) < kFenceMarginM)) {return false;}
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(dist(from, to))));   // every metre along the leg
  for (int k = 0; k <= steps; ++k) {
    const NE p{from.n + (to.n - from.n) * k / steps, from.e + (to.e - from.e) * k / steps};
    if (!insidePolygon(p, area.inclusion)) {return false;}
    for (const auto & x : area.exclusions) {
      if (x.size() >= 3 && insidePolygon(p, x)) {return false;}
    }
  }
  return true;
}

inline double bearingDeg(const NE & from, const NE & to)
{
  double b = std::atan2(to.e - from.e, to.n - from.n) * 180.0 / kPi;
  return b < 0.0 ? b + 360.0 : b;
}

inline double angleDiffDeg(double a, double b)
{
  double d = std::fmod(a - b + 540.0, 360.0) - 180.0;
  return std::fabs(d);
}

inline double wrapPi(double a)   // [-pi, pi), as PX4's matrix::wrap_pi
{
  const double w = std::fmod(a + kPi, 2.0 * kPi);
  return (w < 0.0 ? w + 2.0 * kPi : w) - kPi;
}

// The heading to send PX4 now so that it ends up at `target` (rad from north) from `current`.
// PX4 v1.15 smooths a goto heading as a "velocity" limited to [-pi, pi) along the shortest turn
// (HeadingSmoothing.cpp:38-57, VelocitySmoothing.cpp:165). A turn that would pass south (-pi) going west to east
// stops there for good: after a look south at one pad, the drone never turned to face the next pad and the camera
// looked away from it the whole time (SITL). Such a turn is sent the other way round, a quarter turn at a time.
inline double px4ReachableHeading(double current, double target)
{
  constexpr double kSouthBandRad = 1.0 * kPi / 180.0;
  const double t = wrapPi(target);
  if (!std::isfinite(current)) {return t;}
  double c = wrapPi(current);
  if (c > kPi - kSouthBandRad) {c = -kPi;}   // PX4 holds -pi while the vehicle reports about +pi
  const double d = wrapPi(t - c);           // PX4's shortest turn
  if (c + d >= -kPi || std::fabs(wrapPi(t - kPi)) <= kSouthBandRad) {return t;}
  return wrapPi(c + kPi / 2.0);
}

// ---------------------------------------------------------------------------------------------------------------
// Watcher: PX4 RTL pausing above a pad (rtl_direct.cpp LOITER_HOLD for RTL_LAND_DELAY at RTL_DESCEND_ALT above the
// destination). Triggers on nav_state AUTO_RTL plus position, never on the failsafe flag: a datalink-loss RTL has
// failsafe set, an operator RTL doesn't, and both pause the same way. A plain Hold (incl. the COM_FAIL_ACT_T Hold
// before a failsafe RTL) and Land are never taken over.

struct VehicleSample
{
  double t{0.0};            // s, monotonic
  bool armed{false};
  uint8_t nav_state{0};
  bool pos_valid{false};
  NE pos;
  double up{0.0};           // m above Home
  double vz{0.0};           // m/s, NED (down positive)
  std::optional<bool> in_air;   // PX4 land detector (estimator_status_flags.cs_in_air) when fresh
};

class Watcher
{
public:
  struct Config
  {
    double over_pad_m{3.0};      // horizontal distance to the pad centre
    double max_vz{0.3};          // |vz| m/s: paused, not descending
    double band_m{3.0};          // |height above pad - RTL_DESCEND_ALT|
    double min_height_m{2.0};    // used when RTL_DESCEND_ALT is not known
    double settle_s{1.0};        // condition held this long
  };

  Watcher() = default;
  explicit Watcher(Config c) : _c(c) {}

  // The pad index to check, once the pause condition held for settle_s; nullopt otherwise. descend_alt < 0 = unknown.
  std::optional<size_t> update(const VehicleSample & s, const Site & site, double descend_alt)
  {
    if (s.pos_valid && site.valid) {
      bool near_any = false;
      for (const auto & p : site.pads) {near_any = near_any || dist(s.pos, p.pos) <= kPadCylinderM;}
      if (!near_any) {_approach_from = s.pos;}
    }
    const auto pad = pauseOver(s, site, descend_alt);
    if (!pad) {
      _cand.reset();
      return std::nullopt;
    }
    if (!_cand || *_cand != *pad) {
      _cand = pad;
      _since = s.t;
    }
    if (s.t - _since + 1e-9 < _c.settle_s) {return std::nullopt;}
    _since = s.t;   // a refused switch retries every settle_s, not every sample
    return pad;
  }

  std::optional<size_t> pauseOver(const VehicleSample & s, const Site & site, double descend_alt) const
  {
    if (!site.valid || !s.armed || s.nav_state != kNavAutoRtl || !s.pos_valid) {return std::nullopt;}
    if (s.in_air.has_value() && !*s.in_air) {return std::nullopt;}
    if (!std::isfinite(s.vz) || std::fabs(s.vz) > _c.max_vz) {return std::nullopt;}
    for (size_t i = 0; i < site.pads.size(); ++i) {
      const Pad & p = site.pads[i];
      if (dist(s.pos, p.pos) > _c.over_pad_m) {continue;}
      const double h = s.up - p.ground;
      const bool in_band = descend_alt >= 0.0 ? std::fabs(h - descend_alt) <= _c.band_m : h >= _c.min_height_m;
      if (in_band) {return i;}
    }
    return std::nullopt;
  }

  std::optional<NE> approachFrom() const {return _approach_from;}
  void forgetApproach() {_approach_from.reset();}

private:
  Config _c;
  std::optional<size_t> _cand;
  double _since{0.0};
  std::optional<NE> _approach_from;
};

// ---------------------------------------------------------------------------------------------------------------
// LZ_CHECK state machine.

enum class Occupied : uint8_t {Unknown = 0, No = 1, Yes = 2};   // LzAssessment.OCCUPIED_*

struct Assessment
{
  Occupied occupied{Occupied::Unknown};
  std::vector<std::pair<std::string, double>> occupants;   // (label, m from the pad centre)
  bool frame_saw_spot{false};
  double received_t{-1e9};                                // s, monotonic receive time
};

enum class Phase {Idle, Standoff, Look, Return, Divert, Holding, Landing};

inline const char * phaseName(Phase p)
{
  switch (p) {
    case Phase::Idle: return "IDLE";
    case Phase::Standoff: return "STANDOFF";
    case Phase::Look: return "LOOK";
    case Phase::Return: return "RETURN";
    case Phase::Divert: return "DIVERT";
    case Phase::Holding: return "HOLDING";
    case Phase::Landing: return "LANDING";
  }
  return "?";
}

enum class Request {None, Land, Hold};   // a PX4 mode switch the node must send now

struct Setpoint
{
  NE pos;
  double up{0.0};
  std::optional<double> heading_rad;   // from north
};

struct CheckInput
{
  double t{0.0};
  NE pos;
  double up{0.0};
  const std::map<std::string, Assessment> * assessments{nullptr};
  std::optional<double> heading_rad{};   // vehicle heading from north; unknown: the look starts on arrival
};

class LzCheck
{
public:
  struct Config
  {
    double look_s{5.0};              // look this long from the standoff
    double arrive_m{2.5};            // horizontal arrival radius
    double land_arrive_m{1.0};       // over the pad this closely before Land: PX4 Land comes down where it starts
    double arrive_up_m{2.0};         // vertical arrival tolerance at the standoff
    double cam_pitch_deg{45.0};      // camera pitched down: it can't see the pad from straight above it
    double look_heading_deg{15.0};   // the look starts once the drone faces the pad this closely
    double assessment_max_age_s{3.0};
    double speed_mps{5.0};           // leg timeouts are sized from this
    double leg_margin_s{15.0};
    double pad_separation_m{8.0};    // pads closer than this to an occupied one are the same spot
    double land_retry_s{1.0};
  };

  LzCheck() = default;
  explicit LzCheck(Config c) : _c(c) {}

  // Begin checking site.pads[pad] (the drone is paused above it). approach_from: where the drone came from.
  void start(const Site & site, size_t pad, const CheckInput & in, std::optional<NE> approach_from)
  {
    _site = site;
    _tried.clear();
    _occupants.clear();
    _outcome.clear();
    _approach_from = approach_from;
    beginPad(pad, in);
  }

  // Run once per setpoint update while LZ_CHECK is active.
  Request step(const CheckInput & in)
  {
    Request req = std::exchange(_pending, Request::None);
    if (_phase == Phase::Idle) {return req;}
    const Pad & pad = _site.pads[_pad];
    const auto a = fresh(pad.id, in);
    switch (_phase) {
      case Phase::Standoff:
        if (a && a->occupied == Occupied::Yes) {occupied(*a, in); break;}
        if (arrived(in, _sp.pos, true) && facing(in)) {
          _phase = Phase::Look;
          _phase_t = in.t;
          _saw = false;
          _look_up = in.up - pad.ground;
          event("looking at " + pad.name + " from " + num(_look_up) + " m above its ground", false);
        } else if (in.t - _phase_t > _leg_timeout) {
          notChecked(arrived(in, _sp.pos, true) ? "the drone did not turn to face the landing spot in time" :
            "the standoff point was not reached in time", in);
        }
        break;
      case Phase::Look:
        if (a && a->occupied == Occupied::Yes) {occupied(*a, in); break;}
        if (a && a->occupied == Occupied::No && a->frame_saw_spot) {_saw = true;}
        if (in.t - _phase_t >= _c.look_s) {
          if (_saw) {
            _outcome = "clear";
            _land_msg = "landing spot " + pad.name + " clear after a " + num(_c.look_s) + " s look from " +
              num(_look_up) + " m above its ground: landing";
            _land_alert = false;
            goReturn(in);
          } else {
            notChecked(a ? "the landing spot never entered the camera view" : "no camera detections", in);
          }
        }
        break;
      case Phase::Return:
        if (a && a->occupied == Occupied::Yes) {occupied(*a, in); break;}
        if (dist(in.pos, pad.pos) <= _c.land_arrive_m || in.t - _phase_t > _leg_timeout) {
          land(in, _land_msg, _land_alert);
        }
        break;
      case Phase::Divert:
        if (a && a->occupied == Occupied::Yes) {occupied(*a, in); break;}
        if (arrived(in, pad.pos, false)) {
          beginPad(_pad, in);
        } else if (in.t - _phase_t > _leg_timeout) {
          hold(in, "could not reach " + pad.name + " in time");
        }
        break;
      case Phase::Landing:
        if (in.t - _land_t >= _c.land_retry_s) {   // PX4 hasn't switched to Land yet: ask again
          _land_t = in.t;
          req = Request::Land;
        }
        break;
      case Phase::Holding:
      case Phase::Idle:
        break;
    }
    if (_pending != Request::None) {req = std::exchange(_pending, Request::None);}
    return req;
  }

  // ---- pilot overrides (LzCommand) ----
  bool landNow(const CheckInput & in, std::string & why)
  {
    if (_phase == Phase::Idle) {why = "no landing check running"; return false;}
    _outcome = "forced";
    _sp = Setpoint{in.pos, in.up, _sp.heading_rad};
    land(in, "pilot: land now, landing spot not checked", true);
    why = "landing now";
    return true;
  }

  bool divertTo(const std::string & id, const CheckInput & in, std::string & why)
  {
    if (_phase == Phase::Idle) {why = "no landing check running"; return false;}
    size_t idx = _site.pads.size();
    for (size_t i = 0; i < _site.pads.size(); ++i) {if (_site.pads[i].id == id) {idx = i;}}
    if (idx == _site.pads.size()) {why = "no landing pad " + id; return false;}
    const double up = transitUp(_site.pads[idx], in);
    if (!fenceAllows(_site.area, in.pos, _site.pads[idx].pos, up)) {
      why = _site.pads[idx].name + " can't be reached inside the flight area";
      return false;
    }
    _tried.erase(id);
    goDivert(idx, up, in, "pilot: divert to " + _site.pads[idx].name, false);
    why = "diverting to " + _site.pads[idx].name;
    return true;
  }

  bool cancel(std::string & why)
  {
    if (_phase == Phase::Idle) {why = "no landing check running"; return false;}
    _outcome = "cancelled";
    _phase = Phase::Idle;
    _pending = Request::Hold;
    event("pilot cancelled the landing check: holding", true);
    why = "landing check cancelled: holding";
    return true;
  }

  // PX4 left LZ_CHECK. landing_started: it is now in Land (what we asked for).
  void deactivated(bool landing_started)
  {
    if (_phase == Phase::Idle) {return;}
    const bool expected = _phase == Phase::Landing && landing_started;
    _phase = Phase::Idle;
    _pending = Request::None;
    if (!expected) {
      _outcome = "stood_down";
      event("landing check stood down: the pilot or PX4 took over", true);
    }
  }

  // ---- state for the node and the status topic ----
  Phase phase() const {return _phase;}
  bool active() const {return _phase != Phase::Idle;}
  const Setpoint & setpoint() const {return _sp;}
  const Pad * pad() const {return _phase == Phase::Idle || _pad >= _site.pads.size() ? nullptr : &_site.pads[_pad];}
  const std::string & outcome() const {return _outcome;}
  const std::string & message() const {return _message;}
  bool alert() const {return _alert;}
  uint32_t eventSeq() const {return _event_seq;}
  const std::vector<std::string> & occupants() const {return _occupants;}
  std::vector<std::string> tried() const {return {_tried.begin(), _tried.end()};}
  double lookHeight() const {return _look_up;}

private:
  std::optional<Assessment> fresh(const std::string & id, const CheckInput & in) const
  {
    if (!in.assessments) {return std::nullopt;}
    const auto it = in.assessments->find(id);
    if (it == in.assessments->end() || in.t - it->second.received_t > _c.assessment_max_age_s ||
      it->second.occupied == Occupied::Unknown)
    {
      return std::nullopt;
    }
    return it->second;
  }

  // The camera only sees the pad once the drone faces it (setpoint heading toward the pad).
  bool facing(const CheckInput & in) const
  {
    if (!_sp.heading_rad || !in.heading_rad || !std::isfinite(*in.heading_rad)) {return true;}
    return angleDiffDeg(*in.heading_rad * 180.0 / kPi, *_sp.heading_rad * 180.0 / kPi) <= _c.look_heading_deg;
  }

  bool arrived(const CheckInput & in, const NE & target, bool check_up) const
  {
    return dist(in.pos, target) <= _c.arrive_m && (!check_up || std::fabs(in.up - _sp.up) <= _c.arrive_up_m);
  }

  double legTimeout(const NE & from, const NE & to) const
  {
    return 2.0 * dist(from, to) / std::max(0.5, _c.speed_mps) + _c.leg_margin_s;
  }

  // Height to fly to another pad: never below the cruise floor above the pad we leave or the one we fly to, never
  // a descent on the way.
  double transitUp(const Pad & to, const CheckInput & in) const
  {
    double up = std::max(in.up, to.ground + _site.floor);
    if (_pad < _site.pads.size()) {up = std::max(up, _site.pads[_pad].ground + _site.floor);}
    return up;
  }

  void beginPad(size_t pad_idx, const CheckInput & in)
  {
    _pad = pad_idx;
    const Pad & pad = _site.pads[_pad];
    _look_up = NAN;
    _outcome.clear();   // a new pad: its own outcome (the one we left stays in the event log)
    const double h = in.up - pad.ground;
    const double look_h = std::max(_site.floor, h);
    const auto a = fresh(pad.id, in);
    _phase = Phase::Standoff;   // non-idle while deciding, so occupied()/notChecked() run normally
    _sp = Setpoint{in.pos, in.up, std::nullopt};
    if (!a) {
      land(in, "landing spot " + pad.name + " NOT checked: no camera detections; landing", true);
      _outcome = "not_checked";
      return;
    }
    if (a->occupied == Occupied::Yes) {
      occupied(*a, in);
      return;
    }
    // The camera looks 45 deg down and forward: from straight above, the pad is out of view. Look from a standoff
    // look_h / tan(pitch) away, preferably on the side the drone came from, inside the flight area.
    const double pitch = std::clamp(std::fabs(_c.cam_pitch_deg), 1.0, 90.0);
    const double d = pitch > 89.5 ? 0.0 : look_h / std::tan(pitch * kPi / 180.0);
    const double up = pad.ground + look_h;
    std::vector<double> bearings;
    std::optional<double> pref;
    if (_approach_from && dist(*_approach_from, pad.pos) >= 1.0) {
      pref = bearingDeg(pad.pos, *_approach_from);
    } else if (dist(in.pos, pad.pos) >= 1.0) {
      pref = bearingDeg(pad.pos, in.pos);
    }
    std::vector<double> compass{0, 45, 90, 135, 180, 225, 270, 315};
    if (pref) {
      bearings.push_back(*pref);
      std::stable_sort(compass.begin(), compass.end(),
        [&](double x, double y) {return angleDiffDeg(x, *pref) < angleDiffDeg(y, *pref);});
    }
    for (double b : compass) {
      if (std::none_of(bearings.begin(), bearings.end(), [&](double x) {return angleDiffDeg(x, b) <= 1.0;})) {
        bearings.push_back(b);
      }
    }
    for (double b : bearings) {
      const NE c{pad.pos.n + d * std::cos(b * kPi / 180.0), pad.pos.e + d * std::sin(b * kPi / 180.0)};
      if (!fenceAllows(_site.area, in.pos, c, up) || !fenceAllows(_site.area, c, pad.pos, up)) {continue;}
      _sp = Setpoint{c, up, d > 0.1 ? std::optional<double>(std::atan2(pad.pos.e - c.e, pad.pos.n - c.n)) :
        std::nullopt};
      _phase_t = in.t;
      _leg_timeout = legTimeout(in.pos, c);
      event("checking landing spot " + pad.name + ": flying to a standoff " + num(d) + " m away at " +
        num(look_h) + " m above its ground", false);
      return;
    }
    land(in, "landing spot " + pad.name + " NOT checked: no standoff point inside the flight area; landing", true);
    _outcome = "not_checked";
  }

  void notChecked(const std::string & why, const CheckInput & in)
  {
    _outcome = "not_checked";
    _land_msg = "landing spot " + _site.pads[_pad].name + " NOT checked: " + why + "; landing anyway";
    _land_alert = true;
    goReturn(in);
  }

  void goReturn(const CheckInput & in)
  {
    const Pad & pad = _site.pads[_pad];
    if (dist(in.pos, pad.pos) <= _c.land_arrive_m) {
      land(in, _land_msg, _land_alert);
      return;
    }
    _phase = Phase::Return;
    _phase_t = in.t;
    _leg_timeout = legTimeout(in.pos, pad.pos);
    _sp = Setpoint{pad.pos, _sp.up, _sp.heading_rad};
  }

  void occupied(const Assessment & a, const CheckInput & in)
  {
    const Pad & pad = _site.pads[_pad];
    _tried.insert(pad.id);
    _occupants.clear();
    std::string who;
    for (const auto & o : a.occupants) {
      _occupants.push_back(o.first + " " + num(o.second, 1) + " m");
      who += (who.empty() ? "" : ", ") + _occupants.back();
    }
    _outcome = "occupied";
    // Next: the nearest untried pad that isn't the same spot, isn't seen occupied, and can be reached.
    std::optional<size_t> best;
    double best_d = INFINITY, best_up = 0.0;
    for (size_t i = 0; i < _site.pads.size(); ++i) {
      const Pad & q = _site.pads[i];
      if (_tried.count(q.id)) {continue;}
      bool same_spot = false;
      for (const auto & t : _tried) {
        const Pad * tp = _site.find(t);
        same_spot = same_spot || (tp && dist(tp->pos, q.pos) <= _c.pad_separation_m);
      }
      const auto qa = fresh(q.id, in);
      if (same_spot || (qa && qa->occupied == Occupied::Yes)) {continue;}
      const double up = transitUp(q, in);
      if (!fenceAllows(_site.area, in.pos, q.pos, up)) {continue;}
      const double d = dist(in.pos, q.pos);
      if (d < best_d) {best = i; best_d = d; best_up = up;}
    }
    const std::string where = "landing spot " + pad.name + " occupied (" + (who.empty() ? "someone" : who) + ")";
    if (best) {
      goDivert(*best, best_up, in, where + ": diverting to " + _site.pads[*best].name + " at " +
        num(best_up - _site.pads[*best].ground) + " m above its ground", true);
    } else {
      _sp = Setpoint{pad.pos, std::max(in.up, pad.ground + _site.floor), std::nullopt};
      _phase = Phase::Holding;
      _phase_t = in.t;
      event(where + ": no clear landing spot left, holding above it for the pilot", true);
    }
  }

  void goDivert(size_t idx, double up, const CheckInput & in, const std::string & msg, bool alert)
  {
    const Pad & q = _site.pads[idx];
    _pad = idx;
    _phase = Phase::Divert;
    _phase_t = in.t;
    _leg_timeout = legTimeout(in.pos, q.pos);
    _sp = Setpoint{q.pos, up, dist(in.pos, q.pos) > 1.0 ?
      std::optional<double>(std::atan2(q.pos.e - in.pos.e, q.pos.n - in.pos.n)) : std::nullopt};
    _approach_from = in.pos;
    event(msg, alert);
  }

  void hold(const CheckInput & in, const std::string & why)
  {
    _sp = Setpoint{in.pos, in.up, _sp.heading_rad};
    _phase = Phase::Holding;
    _phase_t = in.t;
    event(why + ": holding for the pilot", true);
  }

  // Land is the last step: PX4's Land is exempt from the datalink-loss failsafe (failsafe.cpp:435-440), and leaving
  // it while the link is lost would re-trigger the datalink-loss Return.
  void land(const CheckInput & in, const std::string & msg, bool alert)
  {
    _phase = Phase::Landing;
    _land_t = in.t;
    _pending = Request::Land;
    event(msg, alert);
  }

  void event(const std::string & msg, bool alert)
  {
    _message = msg;
    _alert = alert;
    ++_event_seq;
  }

  static std::string num(double v, int decimals = 0)
  {
    char b[32];
    std::snprintf(b, sizeof(b), "%.*f", decimals, v);
    return b;
  }

  Config _c;
  Site _site;
  Phase _phase{Phase::Idle};
  size_t _pad{0};
  Setpoint _sp;
  double _phase_t{0.0}, _leg_timeout{0.0}, _land_t{0.0};
  double _look_up{NAN};
  bool _saw{false};
  std::set<std::string> _tried;
  std::optional<NE> _approach_from;
  std::string _outcome, _message, _land_msg;
  bool _alert{false}, _land_alert{false};
  uint32_t _event_seq{0};
  std::vector<std::string> _occupants;
  Request _pending{Request::None};
};

}  // namespace drone_landing
