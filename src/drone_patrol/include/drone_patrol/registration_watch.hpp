// Is a px4_ros2 registration (external mode or arming check) still in force in PX4? Pure logic, used by drone_patrol
// and drone_landing, unit-tested in test/test_registration_watch.cpp.
//
// PX4 v1.15.4 asks every registered check every 300 ms and counts a reply only within 50 ms and with the current
// request id (commander/HealthAndArmingChecks/checks/externalChecks.hpp:71-74, externalChecks.cpp:228-275). After 3
// misses in a row it removes a plain arming check at once (externalChecks.cpp:256-260) and flags a mode unresponsive
// (:262-269); a flagged mode is removed while it isn't selected and the vehicle is disarmed, in SITL also when armed
// (ModeManagement.cpp:374-408). Nobody is told: px4-ros2-interface-lib 1.4.0 keeps replying with the stale id
// (src/components/health_and_arming_checks.cpp:35-48) and has no re-register hook; the request carries no
// valid-registration mask before PX4 1.16. A dropped plain check stops clearing arming bits, so arming is allowed.
// Two signals therefore:
//  - PX4's own, for modes: failsafe_flags.mode_req_other has the mode's nav_state bit while the mode is not registered
//    or flagged unresponsive (externalChecks.cpp:129-133, :314-320). Our modes never fail their own check, so after
//    the first reply (PX4 starts from an all-false reply, externalChecks.cpp:71-73) the bit means exactly that.
//  - Our own replies, for plain checks: request ids seen since our last reply. Two missed requests in a row already
//    allow a drop (a third reply after its 50 ms is a miss too), so 3 ids without a reply count as lost.
// A plain check that is lost stays lost until it is registered again: PX4 never takes it back.
#pragma once

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>

namespace drone_patrol {

constexpr int kUnansweredUntilLost = 3;
// Wall time between two requests that means >= 3 PX4 cycles (300 ms) even at half real time; also covers the uint8
// request id wrapping during a long stall.
constexpr double kRequestGapLostS = 2.0;
// PX4's flags from before the registration and its all-false first reply can still arrive this long after it.
constexpr double kRegisterGraceS = 1.5;
// Between unregistering and registering again: PX4 handles new registrations before unregistrations in the same
// cycle (ModeManagement.cpp:412-413), so a register sent together with the old unregister could be removed by it.
constexpr double kReregisterDelayS = 0.5;
// The node's own thread did not run for this long: at real time PX4 sent >= 3 requests and their 50 ms passed
// meanwhile, so a plain check is gone. Caught before the node publishes anything after the stall.
constexpr double kStallLostS = 1.1;
// vehicle_status older than this: armed state unknown, so no re-registration.
constexpr double kArmedStateStaleS = 3.0;
// A node silent this long may have missed 3 of PX4's 300 ms requests, so PX4 may have flagged its mode unresponsive
// meanwhile: what the node last heard from PX4 no longer counts (requirePx4Confirmation).
constexpr double kStallUnconfirmS = 0.6;

inline bool px4_mode_missing(uint32_t mode_req_other, int nav_state)
{
  return nav_state >= 0 && nav_state < 32 && ((mode_req_other >> nav_state) & 1u) != 0;
}

class RegistrationWatch
{
public:
  explicit RegistrationWatch(std::string what) : _what(std::move(what)) {}

  // Modes PX4 can take back after a stall (drone_landing's LZ_CHECK has no stall rule): in force only once a
  // failsafe_flags sample after the registration grace shows the mode available, and again after every stall of the
  // node, so the node never reports "registered" before PX4 has said so.
  void requirePx4Confirmation() {_confirm = true;}

  void registered(double now)
  {
    _registered = true;
    _since = now;
    _latched.clear();
    _flagged = false;
    _confirmed = false;
    _unanswered = 0;
    _last_id.reset();
  }
  void unregistered()
  {
    _registered = false;
    _latched.clear();
    _flagged = false;
    _confirmed = false;
  }

  // Every periodic callback of the node, before it publishes. After a stall PX4's word must be heard again, unless a
  // failsafe_flags sample was already handled since the node resumed (it arrived after _last_run).
  void ran(double now)
  {
    if (_last_run >= 0.0 && now - _last_run >= kStallUnconfirmS && _flag_t <= _last_run) {_confirmed = false;}
    _last_run = now;
  }

  // Every arming_check_request PX4 sends (our own subscription).
  void requestSeen(uint8_t request_id, double now)
  {
    if (!_registered) {return;}
    if (_last_id) {
      const int step = static_cast<uint8_t>(request_id - *_last_id);
      _unanswered += step;
      if (now - _last_rx_t >= kRequestGapLostS) {_unanswered = kUnansweredUntilLost;}
    } else {
      _unanswered = 1;
    }
    _last_id = request_id;
    _last_rx_t = now;
    if (_unanswered >= kUnansweredUntilLost) {
      latch("PX4 dropped the " + _what + " (no reply to " + std::to_string(_unanswered) + " requests)");
    }
  }
  // Our check callback ran: a reply went out.
  void replied() {_unanswered = 0;}

  // The node's thread ran again after gap_s (its periodic timer).
  void ranAfter(double gap_s)
  {
    if (!_registered || gap_s < kStallLostS) {return;}
    char b[96];
    std::snprintf(b, sizeof(b), " (node stalled %.1f s)", gap_s);
    latch("PX4 dropped the " + _what + b);
  }

  // failsafe_flags.mode_req_other bit for this mode (modes only).
  void px4Flag(bool missing, double now)
  {
    _flagged = _registered && missing && now - _since >= kRegisterGraceS;
    _flag_t = now;
    if (_registered && now - _since >= kRegisterGraceS) {_confirmed = !missing;}
  }

  // Lost because something it shares the executor with was dropped (same misses).
  void markLost(const std::string & why) {if (_registered) {latch(why);}}

  bool registered() const {return _registered;}
  bool lost() const {return _registered && (!_latched.empty() || _flagged);}
  bool inForce() const {return _registered && !lost() && (!_confirm || _confirmed);}
  std::string problem() const
  {
    if (!_registered) {return _what + " not registered with PX4";}
    if (!_latched.empty()) {return _latched;}
    if (_flagged) {return "PX4 dropped the " + _what + " (unregistered or unresponsive)";}
    if (_confirm && !_confirmed) {return _what + " waiting for PX4 to confirm it";}
    return "";
  }

private:
  void latch(const std::string & why) {if (_latched.empty()) {_latched = why;}}

  std::string _what;
  bool _registered{false};
  double _since{0.0};
  std::string _latched;
  bool _flagged{false};
  bool _confirm{false};
  bool _confirmed{false};
  double _flag_t{-1.0};
  double _last_run{-1.0};
  int _unanswered{0};
  std::optional<uint8_t> _last_id;
  double _last_rx_t{0.0};
};

enum class RegistrationAction { None, Alert, Reregister };

// What to do about a lost registration: register again only while PX4 says (freshly) disarmed, since PX4 refuses
// registrations while armed (ModeManagement.cpp:379-393) and a flying vehicle must not lose its modes; otherwise
// raise the alert. status_age_s < 0: no vehicle_status yet.
inline RegistrationAction registration_action(bool lost, bool armed, double status_age_s)
{
  if (!lost) {return RegistrationAction::None;}
  const bool known_disarmed = status_age_s >= 0.0 && status_age_s <= kArmedStateStaleS && !armed;
  return known_disarmed ? RegistrationAction::Reregister : RegistrationAction::Alert;
}

}  // namespace drone_patrol
