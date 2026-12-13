// Keeps one plain PX4 arming check (no mode) registered: make before break, and never an unregister PX4 could apply to
// someone else's registration. Pure logic, used by daa_arming_check.hpp, unit-tested in test/test_plain_check_registrar.cpp.
//
// PX4 v1.18 removes a plain check after 4 missed replies (commander/HealthAndArmingChecks/checks/externalChecks.cpp:
// 275-283) and from then on allows arming (fail-open). Registering again is the only way back, and how it is done
// decides whether PX4 is left without the check:
//  - A new registration takes the lowest free slot (externalChecks.cpp:56-82), which can be the slot PX4 just took
//    from us, and an unregister removes whatever plain check holds the slot it names (externalChecks.cpp:84-99,
//    ModeManagement.cpp:365-367: no name check). So an unregister for an id PX4 may already have dropped can remove a
//    newer registration, ours or another process's. The lib's HealthAndArmingChecks always sends one when destroyed
//    (px4_ros2 registration.hpp:34-37), so this check does not use it.
//  - Instead the replacement is requested at once and the old id is just no longer answered: if PX4 still had it,
//    PX4 removes it itself ~0.95-1.25 s later, well after the replacement is in force (a reply takes one commander
//    cycle). An unregister goes out only on a clean stop, for an id that is not suspected lost.
//  - The old id is not answered while the replacement is pending either: PX4 may have given that slot to a mode, and
//    a plain-check reply under a mode's slot would overwrite the mode's requirements (externalChecks.cpp:125-209).
#pragma once

#include <cstdint>
#include <optional>

namespace drone_patrol {

// No reply to a registration request this long: send a new one (new request id). PX4 answers within a commander
// cycle (ModeManagement.cpp:225-352); the lib waits 1 s too (registration.cpp:132).
constexpr double kRegisterReplyTimeoutS = 1.0;
// PX4 refused (e.g. armed with COM_MODE_ARM_CHK=0, the hardware default, ModeManagement.cpp:390-405; no free slot): ask again after this.
constexpr double kRegisterRetryS = 1.0;

class PlainCheckRegistrar
{
public:
  // A registration request to publish now, with this request id (the caller draws a fresh random one).
  struct Send { uint64_t request_id; };
  // What a registration reply did.
  enum class Reply { Ignored, Registered, Refused };

  // Every tick of the check's thread. lost: the watch says PX4 may have dropped the current id.
  std::optional<Send> tick(double now, bool lost, uint64_t fresh_request_id)
  {
    if (lost && _current) {
      _replaced = _current;   // no longer answered, never unregistered
      _current.reset();
    }
    if (_current) {return std::nullopt;}
    if (_pending && now - _pending_t < kRegisterReplyTimeoutS) {return std::nullopt;}
    if (!_pending && now < _retry_at) {return std::nullopt;}
    _pending = fresh_request_id;
    _pending_t = now;
    return Send{fresh_request_id};
  }

  // A register_ext_component_reply (any component's: matched on our pending request id).
  Reply replyReceived(uint64_t request_id, bool success, int arming_check_id, double now)
  {
    if (!_pending || request_id != *_pending) {return Reply::Ignored;}
    _pending.reset();
    if (!success || arming_check_id < 0) {
      _retry_at = now + kRegisterRetryS;
      return Reply::Refused;
    }
    _current = arming_check_id;
    return Reply::Registered;
  }

  // The id to answer PX4's arming_check_request with; none while (re-)registering.
  std::optional<int> answerId() const {return _current;}
  // The id given up last (for the log): PX4 removes it by itself if it still had it.
  std::optional<int> replacedId() const {return _replaced;}
  bool pending() const {return _pending.has_value();}
  // The id to unregister on a clean stop: only one in force and not suspected lost.
  std::optional<int> unregisterOnStop() const {return _current;}

private:
  std::optional<int> _current;
  std::optional<int> _replaced;
  std::optional<uint64_t> _pending;
  double _pending_t{0.0};
  double _retry_at{0.0};
};

}  // namespace drone_patrol
