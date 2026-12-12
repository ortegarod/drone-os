/**
 * @file drone_controller_px4.cpp
 * @brief PX4-native actions: takeoff (NAV_TAKEOFF), hold (Hold mode), go-to (DO_REPOSITION), orbit (DO_ORBIT).
 *
 * drone_core only sends the command; PX4's own flight modes fly it, so the vehicle keeps flying safely if
 * drone_core dies. Sources: PX4 v1.15.4 (~/ref/PX4-Autopilot-v1.15.4/src/modules/...).
 * All commands go over the bridged in/vehicle_command (uxrce_dds_client/dds_topics.yaml:139).
 */

#include "drone_core/drone_controller.hpp"
#include <px4_msgs/msg/vehicle_command.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>

using px4_msgs::msg::VehicleCommand;
using namespace std::chrono_literals;

namespace {
// DroneOS's own request bounds (not PX4 values). PX4's live GF_MAX_VER_DIST / GF_MAX_HOR_DIST are checked on top;
// a request outside any of them is refused with the reason, never clamped.
constexpr float kTakeoffDefault = 10.0f, kTakeoffMin = 2.0f;                         // m above Home
constexpr float kDroneOsMaxHeightM = 120.0f;                                         // m above Home: regulatory ceiling
constexpr std::chrono::milliseconds kTakeoffPositionWait{5000};  // takeoff_to: max wait for a valid global position
constexpr float kGotoSpeedMin = 1.0f;                     // m/s; PX4 caps the rest at MPC_XY_VEL_MAX (FlightTaskAuto.cpp:389)
constexpr float kOrbitRadiusMin = 2.0f, kDroneOsOrbitRadiusMax = 300.0f;              // m; PX4: 1 .. MC_ORBIT_RAD_MAX
constexpr float kOrbitSpeedDefault = 3.0f, kOrbitSpeedMax = 10.0f;                   // FlightTaskOrbit.hpp:73
constexpr float kOrbitAccMax = 2.0f;                                                 // FlightTaskOrbit.hpp:74
constexpr uint8_t kOrbitYawFaceCenter = 0, kOrbitYawTangent = 3;                     // msg/OrbitStatus.msg:2,5
constexpr float kPx4MainModeAuto = 4.0f, kPx4SubModeLoiter = 3.0f;                   // commander/px4_custom_mode.h:48,60
constexpr float kForceDisarmMagic = 21196.0f;                                        // MAVLink MAV_CMD_COMPONENT_ARM_DISARM param2 force value
constexpr std::chrono::milliseconds kKillConfirmTimeout{1000};                       // Commander.cpp:1896-1898 vehicle_status publish interval (500 ms) x2
constexpr std::chrono::milliseconds kKillPollInterval{25};                           // <= 50 ms vehicle_status arming_state poll
constexpr uint8_t kNavStateHold = 4;                                                 // VehicleStatus.msg:38 AUTO_LOITER
constexpr std::chrono::milliseconds kHoldConfirmPoll{25};
constexpr std::chrono::milliseconds kHoldConfirmTimeout{2000};                       // vehicle_status publishes on change, else 2 Hz

double distance_m(double lat1, double lon1, double lat2, double lon2) {
    constexpr double R = 6371000.0;
    const double p1 = lat1 * M_PI / 180.0, p2 = lat2 * M_PI / 180.0;
    const double dp = p2 - p1, dl = (lon2 - lon1) * M_PI / 180.0;
    const double a = std::sin(dp / 2) * std::sin(dp / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
    return 2.0 * R * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
}
int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

std::string DroneController::height_limit_problem(const std::string& what, float height_m) const {
    char m[160];
    if (height_m > kDroneOsMaxHeightM) {
        std::snprintf(m, sizeof(m), "%s refused: %.1f m above Home is above DroneOS's %.0f m height limit", what.c_str(),
                      height_m, kDroneOsMaxHeightM);
        return m;
    }
    // PX4 geofence ceiling above Home (geofence_params.c:105; 0 = none). Not reported: only the DroneOS bound applies.
    double gf_ver = 0.0;
    if (drone_state_->px4_param("GF_MAX_VER_DIST", gf_ver) && gf_ver > 0.0 && height_m > gf_ver) {
        std::snprintf(m, sizeof(m), "%s refused: %.1f m above Home is above PX4's GF_MAX_VER_DIST (%.0f m)", what.c_str(),
                      height_m, gf_ver);
        return m;
    }
    return "";
}

std::string DroneController::effective_speed_note(float requested_mps) const {
    char m[128];
    double cruise = 0.0, vel_max = 0.0;
    if (requested_mps <= 0.0f) {
        if (drone_state_->px4_param("MPC_XY_CRUISE", cruise)) {
            std::snprintf(m, sizeof(m), "%.1f m/s = PX4's MPC_XY_CRUISE", cruise);
            return m;
        }
        return "PX4's MPC_XY_CRUISE speed (not reported)";
    }
    if (drone_state_->px4_param("MPC_XY_VEL_MAX", vel_max) && vel_max > 0.0 && requested_mps > vel_max) {
        std::snprintf(m, sizeof(m), "%.1f m/s: PX4 caps %.1f m/s at MPC_XY_VEL_MAX", vel_max, requested_mps);
        return m;
    }
    std::snprintf(m, sizeof(m), "%.1f m/s", requested_mps);
    return m;
}

std::string DroneController::ack_to_string(uint8_t result) {
    switch (result) {
        case 0: return "accepted";
        case 1: return "temporarily rejected";
        case 2: return "denied";
        case 3: return "unsupported";
        case 4: return "failed";
        case DroneAgent::RESULT_NO_REPLY: return "no reply from PX4";
        default: return "result " + std::to_string(result);
    }
}

void DroneController::run_after(std::chrono::milliseconds delay, std::function<void()> fn) {
    auto holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
    std::lock_guard<std::mutex> lock(timers_mutex_);
    *holder = node_->create_wall_timer(delay, [this, holder, fn]() {
        {
            std::lock_guard<std::mutex> tlock(timers_mutex_);
            if (*holder) {
                (*holder)->cancel();
                auto self = *holder;
                oneshot_timers_.erase(std::remove(oneshot_timers_.begin(), oneshot_timers_.end(), self), oneshot_timers_.end());
            }
        }
        fn();
    });
    oneshot_timers_.push_back(*holder);
}

void DroneController::release_control_to_px4(const char* why) {
    // drone_core never fights a PX4 mode: stop our mission and setpoint stream before handing over.
    const auto ms = mission_manager_->get_mission_status();
    if (std::string(why) == "hold") {
        // Hold pauses a running mission (current_item kept, RESUME continues); a paused one stays paused
        if (ms.mission_running) {
            RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: pausing running mission.", name_.c_str(), why);
            mission_manager_->pause_mission();
        }
    } else if (ms.mission_running || ms.mission_paused) {
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: stopping %s mission.", name_.c_str(), why,
                    ms.mission_running ? "running" : "paused");
        mission_manager_->stop_mission();
    }
    if (offboard_control_->is_active()) {
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: stopping offboard setpoints.", name_.c_str(), why);
        offboard_control_->stop();
    }
}

void DroneController::create_px4_action_services() {
    takeoff_to_service_ = node_->create_service<drone_interfaces::srv::Takeoff>(
        "/" + name_ + "/takeoff_to",
        [this](rclcpp::Service<drone_interfaces::srv::Takeoff>::SharedPtr s, const std::shared_ptr<rmw_request_id_t> h,
               const std::shared_ptr<drone_interfaces::srv::Takeoff::Request> r) { takeoff_to_callback(s, h, r); });
    hold_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "/" + name_ + "/hold",
        [this](rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr s, const std::shared_ptr<rmw_request_id_t> h,
               const std::shared_ptr<std_srvs::srv::Trigger::Request> r) { hold_callback(s, h, r); });
    goto_location_service_ = node_->create_service<drone_interfaces::srv::GotoLocation>(
        "/" + name_ + "/goto_location",
        [this](rclcpp::Service<drone_interfaces::srv::GotoLocation>::SharedPtr s, const std::shared_ptr<rmw_request_id_t> h,
               const std::shared_ptr<drone_interfaces::srv::GotoLocation::Request> r) { goto_location_callback(s, h, r); });
    orbit_service_ = node_->create_service<drone_interfaces::srv::Orbit>(
        "/" + name_ + "/orbit",
        [this](rclcpp::Service<drone_interfaces::srv::Orbit>::SharedPtr s, const std::shared_ptr<rmw_request_id_t> h,
               const std::shared_ptr<drone_interfaces::srv::Orbit::Request> r) { orbit_callback(s, h, r); });
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering PX4-native services: takeoff_to, hold, goto_location, orbit",
                name_.c_str());
}

// --- Takeoff: NAV_TAKEOFF switches to Takeoff mode (Commander.cpp:1035-1044); navigator climbs to param7 (AMSL)
// at the current lat/lon when param5/6 are NaN (navigator_main.cpp:595-634, takeoff.cpp:99-117), then holds
// (takeoff.cpp:71-75). Then ARM (Commander.cpp:923).
void DroneController::takeoff_to_callback(rclcpp::Service<drone_interfaces::srv::Takeoff>::SharedPtr service,
                                          const std::shared_ptr<rmw_request_id_t> header,
                                          const std::shared_ptr<drone_interfaces::srv::Takeoff::Request> request) {
    auto resp = std::make_shared<drone_interfaces::srv::Takeoff::Response>();
    auto reply = [service, header, resp](bool ok, const std::string& m) {
        resp->success = ok; resp->message = m; service->send_response(*header, *resp);
    };
    if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
    const std::string locked = traffic_lockout_reason("takeoff_to");
    if (!locked.empty()) return reply(false, locked);
    const std::string not_landed = takeoff_problem("takeoff_to");
    if (!not_landed.empty()) return reply(false, not_landed);
    const float height = request->altitude <= 0.0f ? kTakeoffDefault : request->altitude;
    if (height < kTakeoffMin) {
        char m[96];
        std::snprintf(m, sizeof(m), "takeoff_to refused: %.1f m is below the %.0f m minimum takeoff height", height, kTakeoffMin);
        return reply(false, m);
    }
    const std::string too_high = height_limit_problem("takeoff_to", height);
    if (!too_high.empty()) return reply(false, too_high);
    const float requested_alt = request->altitude;
    leave_no_arm_mode("takeoff_to", reply, [this, reply, resp, requested_alt]() {
        takeoff_to_ready(reply, resp, requested_alt);
    });
}

void DroneController::takeoff_to_ready(const std::function<void(bool, const std::string&)>& reply,
                                       const std::shared_ptr<drone_interfaces::srv::Takeoff::Response>& resp,
                                       float requested_alt) {
    const auto health = drone_state_->get_health();
    if (!(health.status_valid && health.pre_flight_checks_pass))
        return reply(false, "PX4 preflight checks fail (can_arm=false)");

    // PX4's global estimate can drop out for ~1 s (seen on drone1 after landing),
    // so wait up to kTakeoffPositionWait for it instead of refusing on a single sample.
    double lat, lon; float alt;
    if (drone_state_->get_latest_global_position(lat, lon, alt))
        return takeoff_to_send(reply, resp, requested_alt, alt);
    RCLCPP_WARN(node_->get_logger(), "[%s][Controller] takeoff_to: waiting up to %lld ms for a valid global position (%s)",
                name_.c_str(), (long long)kTakeoffPositionWait.count(), drone_state_->global_position_problem().c_str());
    auto timer = std::make_shared<rclcpp::TimerBase::SharedPtr>();
    const auto start = std::chrono::steady_clock::now();
    *timer = node_->create_wall_timer(std::chrono::milliseconds(100),
        [this, timer, start, reply, resp, requested_alt]() {
            double la, lo; float al;
            const bool ok = drone_state_->get_latest_global_position(la, lo, al);
            const bool expired = std::chrono::steady_clock::now() - start >= kTakeoffPositionWait;
            if (!ok && !expired) return;
            (*timer)->cancel();
            if (!ok) {
                const std::string why = drone_state_->global_position_problem();
                RCLCPP_WARN(node_->get_logger(), "[%s][Controller] takeoff_to refused: no valid global position after %lld ms (%s)",
                            name_.c_str(), (long long)kTakeoffPositionWait.count(), why.c_str());
                return reply(false, "no valid global position after " + std::to_string(kTakeoffPositionWait.count()) + " ms: " + why);
            }
            // Re-check what may have changed while waiting
            const std::string not_landed = takeoff_problem("takeoff_to");
            if (!not_landed.empty()) return reply(false, not_landed);
            RCLCPP_INFO(node_->get_logger(), "[%s][Controller] takeoff_to: global position valid after %lld ms",
                        name_.c_str(), (long long)std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - start).count());
            takeoff_to_send(reply, resp, requested_alt, al);
        });
}

void DroneController::takeoff_to_send(const std::function<void(bool, const std::string&)>& reply,
                                      const std::shared_ptr<drone_interfaces::srv::Takeoff::Response>& resp,
                                      float requested_altitude, float alt) {
    const float rel = requested_altitude <= 0.0f ? kTakeoffDefault : requested_altitude;   // checked by the caller
    const float target_amsl = alt + rel;  // disarmed and landed: current position is home (Commander.cpp:1801)
    resp->target_altitude_amsl = target_amsl;
    release_control_to_px4("takeoff_to");
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] takeoff_to: NAV_TAKEOFF to %.1f m AMSL (%.1f m above home)",
                name_.c_str(), target_amsl, rel);

    drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF, NAN, NAN, NAN, NAN, NAN, NAN, target_amsl,
        [this, reply, rel](const DroneAgent::Ack& ack) {
            if (!ack.accepted()) return reply(false, DroneAgent::describe(ack));
            drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f, NAN, NAN, NAN, NAN, NAN,
                [this, reply, rel](const DroneAgent::Ack& arm_ack) {
                    if (arm_ack.accepted()) {
                        char m[96];
                        std::snprintf(m, sizeof(m), "Takeoff to %.1f m above home started (PX4 Takeoff mode)", rel);
                        return reply(true, m);
                    }
                    // Leave the disarmed vehicle in Hold rather than in Takeoff mode
                    drone_agent_->sendVehicleCommandFull(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, kPx4MainModeAuto,
                        kPx4SubModeLoiter, NAN, NAN, NAN, NAN, [](uint8_t) {});
                    reply(false, DroneAgent::describe(arm_ack));
                });
        });
}

// A "land" on the ground, or a flight that ended in RTL/Land, leaves a disarmed PX4 in a mode it won't arm in
// (safety::px4_mode_prevents_arming). Select Hold first, the way a pilot would, and go on once vehicle_status
// shows it: Commander re-runs the arming checks in the same cycle as a nav_state change, before it publishes
// (Commander.cpp:1826-1838), so the next status already carries can_arm for Hold.
void DroneController::leave_no_arm_mode(const std::string& what, std::function<void(bool, const std::string&)> fail,
                                        std::function<void()> next) {
    const uint8_t nav = drone_state_->get_raw_nav_state();
    if (get_arming_state() != ArmingState::DISARMED || !drone_core::safety::px4_mode_prevents_arming(nav)) {
        return next();
    }
    const std::string mode = drone_state_->nav_state_name(nav);
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: PX4 won't arm in %s; switching to Hold first.",
                name_.c_str(), what.c_str(), mode.c_str());
    drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, kPx4MainModeAuto, kPx4SubModeLoiter,
        NAN, NAN, NAN, NAN, [this, what, mode, fail, next](const DroneAgent::Ack& ack) {
            if (!ack.accepted()) {
                return fail(false, what + " refused: PX4 won't arm in " + mode + " and refused Hold (" +
                                   DroneAgent::describe(ack) + ")");
            }
            auto holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
            auto seen = std::make_shared<int>(0);
            const auto start = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lock(timers_mutex_);
            *holder = node_->create_wall_timer(kHoldConfirmPoll, [this, holder, seen, start, what, mode, fail, next]() {
                // Two polls in a row, so the health fields of that same vehicle_status are in as well
                const bool hold = drone_state_->get_raw_nav_state() == kNavStateHold;
                *seen = hold ? *seen + 1 : 0;
                const bool expired = std::chrono::steady_clock::now() - start >= kHoldConfirmTimeout;
                if (*seen < 2 && !expired) return;
                {
                    std::lock_guard<std::mutex> tlock(timers_mutex_);
                    if (!*holder) return;
                    (*holder)->cancel();
                    oneshot_timers_.erase(std::remove(oneshot_timers_.begin(), oneshot_timers_.end(), *holder),
                                          oneshot_timers_.end());
                    holder->reset();
                }
                if (*seen < 2) {
                    return fail(false, what + " refused: PX4 won't arm in " + mode + " and still showed " +
                                       drone_state_->nav_state_name(drone_state_->get_raw_nav_state()) +
                                       " 2 s after accepting Hold");
                }
                RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: PX4 in Hold (left %s).", name_.c_str(),
                            what.c_str(), mode.c_str());
                next();
            });
            oneshot_timers_.push_back(*holder);
        });
}

std::string DroneController::land_on_ground_problem() const {
    if (get_arming_state() != ArmingState::DISARMED || drone_state_->get_landing_state() == LandingState::AIRBORNE) {
        return "";
    }
    return "land refused: " + name_ + " is disarmed on the ground, so there is nothing to land (PX4 Land mode would "
           "only block the next arming)";
}

// --- Hold: DO_SET_MODE AUTO/LOITER (Commander.cpp:785) = PX4 Hold mode.
void DroneController::hold_callback(rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service,
                                    const std::shared_ptr<rmw_request_id_t> header,
                                    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/) {
    auto resp = std::make_shared<std_srvs::srv::Trigger::Response>();
    auto reply = [service, header, resp](bool ok, const std::string& m) {
        resp->success = ok; resp->message = m; service->send_response(*header, *resp);
    };
    if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
    release_control_to_px4("hold");
    drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, kPx4MainModeAuto, kPx4SubModeLoiter,
        NAN, NAN, NAN, NAN, [reply](const DroneAgent::Ack& ack) {
            if (ack.accepted()) return reply(true, "Hold mode (PX4 AUTO_LOITER)");
            reply(false, DroneAgent::describe(ack));
        });
}

// --- Go-to: DO_REPOSITION with param2 bit0 = change mode (required, Commander.cpp:748-752) switches to Hold;
// navigator flies to param5/6/7 at param1 ground speed, heading param4 (navigator_main.cpp:260-340), only if
// armed and the target passes the geofence (navigator_main.cpp:281, 405).
void DroneController::goto_location_callback(rclcpp::Service<drone_interfaces::srv::GotoLocation>::SharedPtr service,
                                             const std::shared_ptr<rmw_request_id_t> header,
                                             const std::shared_ptr<drone_interfaces::srv::GotoLocation::Request> request) {
    auto resp = std::make_shared<drone_interfaces::srv::GotoLocation::Response>();
    auto reply = [service, header, resp](bool ok, const std::string& m) {
        resp->success = ok; resp->message = m; service->send_response(*header, *resp);
    };
    double cur_lat, cur_lon, lat, lon; float cur_alt;
    if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
    const std::string locked = traffic_lockout_reason("goto_location");
    if (!locked.empty()) return reply(false, locked);
    const std::string not_airborne = airborne_problem("goto_location");
    if (!not_airborne.empty()) return reply(false, not_airborne);
    if (!drone_state_->get_latest_global_position(cur_lat, cur_lon, cur_alt)) return reply(false, "no valid global position");
    const DroneState::HomeData home = drone_state_->get_home();
    if (request->frame == drone_interfaces::srv::GotoLocation::Request::FRAME_LOCAL) {
        if (!drone_state_->local_to_global(request->north, request->east, lat, lon))
            return reply(false, "local frame origin not available");
    } else if (request->frame == drone_interfaces::srv::GotoLocation::Request::FRAME_GLOBAL) {
        lat = request->latitude; lon = request->longitude;
        if (std::fabs(lat) > 90.0 || std::fabs(lon) > 180.0) return reply(false, "latitude/longitude out of range");
    } else {
        return reply(false, "frame must be 0 (GLOBAL) or 1 (LOCAL)");
    }
    float alt_amsl = NAN;
    if (request->altitude > 0.0f) {
        if (!home.valid) return reply(false, "PX4 Home not valid (" + home.problem + "); cannot convert altitude above Home");
        const std::string too_high = height_limit_problem("goto_location", request->altitude);
        if (!too_high.empty()) return reply(false, too_high);
        alt_amsl = home.alt_amsl + request->altitude;
    }
    if (request->speed > 0.0f && request->speed < kGotoSpeedMin) {
        char m[96];
        std::snprintf(m, sizeof(m), "goto_location refused: speed %.1f m/s is below %.0f m/s (0 = PX4's MPC_XY_CRUISE)",
                      request->speed, kGotoSpeedMin);
        return reply(false, m);
    }
    // <= 0: PX4 flies at MPC_XY_CRUISE (navigator_main.cpp:297-303); PX4 caps any speed at MPC_XY_VEL_MAX.
    const float speed = request->speed <= 0.0f ? -1.0f : request->speed;
    const std::string speed_note = effective_speed_note(speed);
    float yaw = NAN;
    if (request->heading_deg >= 0.0f) {
        float d = std::fmod(request->heading_deg, 360.0f);
        if (d > 180.0f) d -= 360.0f;
        yaw = d * static_cast<float>(M_PI) / 180.0f;
    }
    resp->target_latitude = lat;
    resp->target_longitude = lon;
    resp->target_altitude_amsl = std::isnan(alt_amsl) ? cur_alt : alt_amsl;
    resp->distance_m = static_cast<float>(distance_m(cur_lat, cur_lon, lat, lon));
    release_control_to_px4("goto_location");
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] goto_location: DO_REPOSITION to %.7f, %.7f, %.1f m AMSL, %.0f m away, speed %.1f",
                name_.c_str(), lat, lon, resp->target_altitude_amsl, resp->distance_m, speed);

    const int64_t sent_ns = steady_ns();
    drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_DO_REPOSITION, speed, 1.0f, 0.0f, yaw, lat, lon, alt_amsl,
        [this, reply, lat, lon, sent_ns, speed_note](const DroneAgent::Ack& ack) {
            if (!ack.accepted()) return reply(false, DroneAgent::describe(ack));
            // Commander only switches mode; the navigator decides. Confirm it took the target from the bridged
            // position_setpoint_triplet (dds_topics.yaml:38).
            run_after(1000ms, [this, reply, lat, lon, sent_ns, speed_note]() {
                double tlat, tlon; int64_t rx;
                const bool have = drone_state_->get_triplet_current(tlat, tlon, rx);
                if (have && rx > sent_ns && distance_m(tlat, tlon, lat, lon) < 1.0) {
                    return reply(true, "Going to target (PX4 Hold mode, " + speed_note + ")");
                }
                reply(false, "PX4 did not take the target (outside geofence?); vehicle is holding");
            });
        });
}

// --- Orbit: DO_ORBIT switches a multicopter to Orbit mode (Commander.cpp:1133-1168); FlightTaskOrbit takes
// param1 = radius (sign = direction, + clockwise), param2 = speed, param3 = yaw behaviour, param5/6 centre,
// param7 AMSL (FlightTaskOrbit.cpp:60-118); speed limited to 10 m/s and sqrt(2*radius) (FlightTaskOrbit.cpp:150-163).
void DroneController::orbit_callback(rclcpp::Service<drone_interfaces::srv::Orbit>::SharedPtr service,
                                     const std::shared_ptr<rmw_request_id_t> header,
                                     const std::shared_ptr<drone_interfaces::srv::Orbit::Request> request) {
    auto resp = std::make_shared<drone_interfaces::srv::Orbit::Response>();
    auto reply = [service, header, resp](bool ok, const std::string& m) {
        resp->success = ok; resp->message = m; service->send_response(*header, *resp);
    };
    double cur_lat, cur_lon, lat, lon; float cur_alt;
    if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
    const std::string locked = traffic_lockout_reason("orbit");
    if (!locked.empty()) return reply(false, locked);
    const std::string not_airborne = airborne_problem("orbit");
    if (!not_airborne.empty()) return reply(false, not_airborne);
    if (!drone_state_->get_latest_global_position(cur_lat, cur_lon, cur_alt)) return reply(false, "no valid global position");
    const DroneState::HomeData home = drone_state_->get_home();
    if (request->frame == drone_interfaces::srv::Orbit::Request::FRAME_LOCAL) {
        if (!drone_state_->local_to_global(request->north, request->east, lat, lon))
            return reply(false, "local frame origin not available");
    } else if (request->frame == drone_interfaces::srv::Orbit::Request::FRAME_GLOBAL) {
        lat = request->latitude; lon = request->longitude;
        if (std::fabs(lat) > 90.0 || std::fabs(lon) > 180.0) return reply(false, "latitude/longitude out of range");
    } else {
        return reply(false, "frame must be 0 (GLOBAL) or 1 (LOCAL)");
    }
    float alt_amsl = NAN;
    if (request->altitude > 0.0f) {
        if (!home.valid) return reply(false, "PX4 Home not valid (" + home.problem + "); cannot convert altitude above Home");
        const std::string too_high = height_limit_problem("orbit", request->altitude);
        if (!too_high.empty()) return reply(false, too_high);
        alt_amsl = home.alt_amsl + request->altitude;
    }
    const float radius = request->radius;
    if (!(radius >= kOrbitRadiusMin && radius <= kDroneOsOrbitRadiusMax)) {
        char m[128];
        std::snprintf(m, sizeof(m), "orbit refused: radius %.1f m is outside DroneOS's %.0f-%.0f m orbit range", radius,
                      kOrbitRadiusMin, kDroneOsOrbitRadiusMax);
        return reply(false, m);
    }
    // PX4 geofence cylinder around Home (geofence_params.c:91; 0 = none): the whole circle must fit inside it.
    double gf_hor = 0.0;
    if (drone_state_->px4_param("GF_MAX_HOR_DIST", gf_hor) && gf_hor > 0.0) {
        if (!home.valid) {
            return reply(false, "orbit refused: PX4 Home not valid (" + home.problem +
                                "); cannot check the circle against GF_MAX_HOR_DIST");
        }
        const double far_edge = distance_m(home.lat, home.lon, lat, lon) + radius;
        if (far_edge > gf_hor) {
            char m[160];
            std::snprintf(m, sizeof(m), "orbit refused: the circle reaches %.0f m from PX4 Home, beyond PX4's "
                          "GF_MAX_HOR_DIST (%.0f m)", far_edge, gf_hor);
            return reply(false, m);
        }
    }
    float speed = request->speed <= 0.0f ? kOrbitSpeedDefault : std::min(request->speed, kOrbitSpeedMax);
    if (speed * speed >= kOrbitAccMax * radius) speed = std::sqrt(kOrbitAccMax * radius);  // PX4 does the same
    resp->center_latitude = lat;
    resp->center_longitude = lon;
    resp->altitude_amsl = std::isnan(alt_amsl) ? cur_alt : alt_amsl;
    resp->speed_used = speed;
    const float yaw_mode = request->face_center ? kOrbitYawFaceCenter : kOrbitYawTangent;
    release_control_to_px4("orbit");
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] orbit: DO_ORBIT centre %.7f, %.7f r=%.1f %s v=%.1f alt=%.1f AMSL yaw=%d",
                name_.c_str(), lat, lon, radius, request->clockwise ? "cw" : "ccw", speed, resp->altitude_amsl,
                static_cast<int>(yaw_mode));
    drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_DO_ORBIT, request->clockwise ? radius : -radius, speed,
        yaw_mode, NAN, lat, lon, alt_amsl, [reply](const DroneAgent::Ack& ack) {
            if (ack.accepted()) return reply(true, "Orbiting (PX4 Orbit mode)");
            reply(false, DroneAgent::describe(ack));
        });
}

// --- Trigger services that send one VehicleCommand and answer with PX4's ack. The reply is deferred until
// PX4's VehicleCommand service answers with the matching vehicle_command_ack (uxrce_dds_client/vehicle_command_srv.cpp:66-75)
// or DroneAgent's 1.5 s timeout fires; success only if PX4 answered ACCEPTED (or IN_PROGRESS).
void DroneController::create_ack_trigger_services() {
    using Trig = std_srvs::srv::Trigger;
    auto make = [this](const std::string& name, std::function<void(std::function<void(bool, const std::string&)>)> body) {
        return node_->create_service<Trig>("/" + name_ + "/" + name,
            [body](rclcpp::Service<Trig>::SharedPtr service, const std::shared_ptr<rmw_request_id_t> header,
                   const std::shared_ptr<Trig::Request>) {
                auto resp = std::make_shared<Trig::Response>();
                body([service, header, resp](bool ok, const std::string& m) {
                    resp->success = ok; resp->message = m; service->send_response(*header, *resp);
                });
            });
    };
    // send one command; reply with PX4's verdict
    auto send = [this](uint16_t cmd, float p1, float p2, float p3, const std::string& ok_msg,
                       std::function<void(bool, const std::string&)> reply, std::function<void()> on_accept = nullptr) {
        if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
        drone_agent_->sendCommand(cmd, p1, p2, p3, NAN, NAN, NAN, NAN, [reply, ok_msg, on_accept](const DroneAgent::Ack& ack) {
            if (!ack.accepted()) return reply(false, DroneAgent::describe(ack));
            if (on_accept) on_accept();
            reply(true, ok_msg + " (PX4 " + DroneAgent::result_name(ack.result) + ")");
        });
    };
    // COMPONENT_ARM_DISARM param1 1/0 (Commander.cpp:923)
    arm_service_ = make("arm", [this, send](auto reply) {
        if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
        leave_no_arm_mode("arm", reply, [send, reply]() {
            send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f, NAN, "Armed", reply);
        });
    });
    disarm_service_ = make("disarm", [send](auto reply) {
        send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, 0.0f, NAN, "Disarmed", reply);
    });
    // NAV_LAND (Commander.cpp:1064), NAV_RETURN_TO_LAUNCH (Commander.cpp:1021), DO_FLIGHTTERMINATION
    land_service_ = make("land", [this, send](auto reply) {
        const std::string grounded = land_on_ground_problem();
        if (!grounded.empty()) {
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), grounded.c_str());
            return reply(false, grounded);
        }
        release_control_to_px4("land");
        send(VehicleCommand::VEHICLE_CMD_NAV_LAND, NAN, NAN, NAN, "Landing (PX4 Land mode)", reply,
             [this]() { clear_traffic_episode("operator land"); });
    });
    return_to_launch_service_ = make("return_to_launch", [this, send](auto reply) {
        release_control_to_px4("return_to_launch");
        send(VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH, NAN, NAN, NAN, "Returning (PX4 RTL mode)", reply,
             [this]() {
                 bool clear_rec = false;
                 {
                     std::lock_guard<std::mutex> lock(traffic_mutex_);
                     clear_rec = traffic_episode_active_ && traffic_episode_recovering_;
                 }
                 if (clear_rec) clear_traffic_episode("operator return_to_launch");
             });
    });
    flight_termination_service_ = make("flight_termination", [send](auto reply) {
        send(VehicleCommand::VEHICLE_CMD_DO_FLIGHTTERMINATION, 1.0f, 0.0f, NAN, "Flight termination", reply);
    });
    // DO_SET_MODE param1=1 (custom), param2=main mode (commander/px4_custom_mode.h:44-55; Commander.cpp:785)
    set_position_mode_service_ = make("set_position_mode", [send](auto reply) {
        send(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, static_cast<float>(Px4CustomMode::POSCTL), NAN, "Position mode", reply);
    });
    // set_offboard: stream at the current pose, switch 1.1 s later (PX4 needs the stream first:
    // HealthAndArmingChecks/checks/offboardCheck.cpp:47-65), reply with PX4's ack to the switch.
    set_offboard_service_ = make("set_offboard", [this](auto reply) {
        const std::string locked = traffic_lockout_reason("set_offboard");
        if (!locked.empty()) return reply(false, locked);
        float cx, cy, cz;
        const float yaw = drone_state_->get_latest_local_yaw();
        if (!drone_agent_->is_service_ready()) return reply(false, "PX4 command service not ready");
        if (!drone_state_->get_latest_local_position(cx, cy, cz) || std::isnan(yaw))
            return reply(false, "Cannot get valid current pose to initialize offboard");
        offboard_control_->set_target_position(cx, cy, cz, yaw);
        offboard_control_->start();
        run_after(std::chrono::milliseconds(1100), [this, reply]() {
            if (!offboard_control_->is_active()) return reply(false, "Offboard stream stopped before the mode switch");
            drone_agent_->sendCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, static_cast<float>(Px4CustomMode::OFFBOARD),
                NAN, NAN, NAN, NAN, NAN, [reply](const DroneAgent::Ack& ack) {
                    if (ack.accepted()) return reply(true, "OFFBOARD (PX4 ACCEPTED); holding current pose");
                    reply(false, DroneAgent::describe(ack));
                });
        });
    });
    // Emergency stop: PX4 force-disarm (Commander.cpp:921-958, disarm() 625-651), confirmed from vehicle_status.
    kill_service_ = make("kill", [this](auto reply) {
        if (!drone_agent_->is_service_ready()) {
            RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Emergency stop NOT sent: PX4 command service not ready",
                         name_.c_str());
            return reply(false, "Emergency stop NOT sent: PX4 command service not ready");
        }
        const ArmingState before = get_arming_state();
        const bool was_disarmed = (before == ArmingState::DISARMED);
        RCLCPP_WARN(node_->get_logger(),
                    "[%s][Controller] Emergency stop: sending ARM_DISARM force-disarm (param2=%.0f, state=%s)",
                    name_.c_str(), kForceDisarmMagic, arming_state_enum_to_string(before).c_str());
        drone_agent_->sendCommand(
            VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, kForceDisarmMagic, NAN, NAN, NAN, NAN, NAN,
            [this, reply, was_disarmed](const DroneAgent::Ack& ack) {
                if (!ack.accepted()) {
                    const std::string msg = "Emergency stop NOT confirmed: " + DroneAgent::describe(ack);
                    RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), msg.c_str());
                    return reply(false, msg);
                }
                auto finish_disarmed = [this, reply, was_disarmed, ack]() {
                    const std::string verdict = ack.replied
                        ? DroneAgent::result_name(ack.result)
                        : "no ack; effect confirmed from vehicle_status";
                    std::string msg;
                    if (!was_disarmed) {
                        msg = "Motors stopped: PX4 disarmed " + name_ + " (" + verdict + ")";
                    } else {
                        const std::string tag = ack.replied ? ("PX4 " + verdict) : verdict;
                        msg = "Already disarmed: motors were not running (" + tag + ")";
                    }
                    RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), msg.c_str());
                    reply(true, msg);
                };
                if (get_arming_state() == ArmingState::DISARMED) {
                    return finish_disarmed();
                }
                auto holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
                auto done = std::make_shared<std::atomic<bool>>(false);
                const auto start = std::chrono::steady_clock::now();
                std::lock_guard<std::mutex> lock(timers_mutex_);
                *holder = node_->create_wall_timer(
                    kKillPollInterval, [this, holder, done, start, reply, finish_disarmed, ack]() {
                        const ArmingState cur = get_arming_state();
                        const bool disarmed = (cur == ArmingState::DISARMED);
                        const bool expired =
                            !disarmed && (std::chrono::steady_clock::now() - start >= kKillConfirmTimeout);
                        if (!disarmed && !expired) {
                            return;
                        }
                        if (done->exchange(true)) {
                            return;
                        }
                        {
                            std::lock_guard<std::mutex> tlock(timers_mutex_);
                            if (*holder) {
                                (*holder)->cancel();
                                auto self = *holder;
                                oneshot_timers_.erase(
                                    std::remove(oneshot_timers_.begin(), oneshot_timers_.end(), self),
                                    oneshot_timers_.end());
                            }
                        }
                        if (disarmed) {
                            finish_disarmed();
                        } else {
                            const std::string verdict = ack.replied
                                ? ("PX4 " + DroneAgent::result_name(ack.result))
                                : "PX4 no ack; effect confirmed from vehicle_status";
                            const std::string msg = "Emergency stop NOT confirmed: " + verdict +
                                " but vehicle_status still shows " + arming_state_enum_to_string(cur) + " after 1.0 s";
                            RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), msg.c_str());
                            reply(false, msg);
                        }
                    });
                oneshot_timers_.push_back(*holder);
            },
            /*emergency=*/true);
    });
}
