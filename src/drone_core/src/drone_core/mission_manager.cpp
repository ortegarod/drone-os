#include "drone_core/mission_manager.hpp"
#include "drone_core/drone_state.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace std::chrono_literals;

namespace drone_core {

bool validate_mission(const std::vector<drone_interfaces::msg::Waypoint>& waypoints, std::string& why) {
    if (waypoints.empty()) {
        why = "Cannot upload empty mission";
        return false;
    }

    const size_t n = waypoints.size();
    const double max_flt = static_cast<double>(std::numeric_limits<float>::max());

    for (size_t i = 0; i < n; ++i) {
        const auto& wp = waypoints[i];
        const std::string prefix = "item " + std::to_string(i) + ": ";

        if (wp.frame != MissionManager::MAV_FRAME_LOCAL_NED) {
            why = prefix + "frame " + std::to_string(static_cast<unsigned>(wp.frame)) +
                  " not supported (only 1 = MAV_FRAME_LOCAL_NED)";
            return false;
        }

        const bool is_waypoint = (wp.command == MissionManager::VEHICLE_CMD_NAV_WAYPOINT);
        const bool is_terminal = (wp.command == MissionManager::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH ||
                                  wp.command == MissionManager::VEHICLE_CMD_NAV_LAND);
        if (!is_waypoint && !is_terminal) {
            why = prefix + "command " + std::to_string(wp.command) + " not supported";
            return false;
        }
        if (is_terminal && i + 1 != n) {
            why = prefix + "command " + std::to_string(wp.command) + " must be the last item";
            return false;
        }

        if (is_waypoint) {
            if (!std::isfinite(wp.latitude) || !std::isfinite(wp.longitude) || !std::isfinite(wp.altitude) ||
                std::abs(wp.latitude) > max_flt || std::abs(wp.longitude) > max_flt) {
                why = prefix + "position not finite";
                return false;
            }
        }

        if (!std::isfinite(wp.acceptance_radius)) {
            why = prefix + "acceptance_radius not finite";
            return false;
        }

        if (!std::isfinite(wp.hold_time) || wp.hold_time < 0.0f) {
            why = prefix + "hold_time must be finite and >= 0";
            return false;
        }

        if (!wp.autocontinue) {
            why = prefix + "autocontinue=false not supported";
            return false;
        }
    }

    why.clear();
    return true;
}

MissionManager::MissionManager(rclcpp::Node* node, const std::string& drone_namespace)
    : node_(node), namespace_(drone_namespace), next_mission_id_(1), drone_state_(nullptr) {
    RCLCPP_INFO(node_->get_logger(), "MissionManager initialized for namespace: %s", namespace_.c_str());
}

MissionManager::~MissionManager() = default;

void MissionManager::set_drone_state(::DroneState* drone_state) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    drone_state_ = drone_state;
}

bool MissionManager::upload_mission(const std::vector<drone_interfaces::msg::Waypoint>& waypoints,
                                    uint32_t& mission_id,
                                    float cruise_speed,
                                    std::string& why) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    mission_id = mission_status_.mission_id;

    if (!validate_mission(waypoints, why)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Mission] Upload refused: %s", namespace_.c_str(), why.c_str());
        return false;
    }
    if (cruise_speed > 0.0f && !(cruise_speed >= MIN_CRUISE_SPEED && cruise_speed <= MAX_CRUISE_SPEED)) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "cruise speed %.1f m/s is outside DroneOS's %.0f-%.0f m/s patrol speed range",
                      cruise_speed, MIN_CRUISE_SPEED, MAX_CRUISE_SPEED);
        why = buf;
        RCLCPP_ERROR(node_->get_logger(), "[%s][Mission] Upload refused: %s", namespace_.c_str(), why.c_str());
        return false;
    }

    // Assign mission ID
    mission_id = next_mission_id_++;

    // Debug: Log incoming waypoints before storage
    RCLCPP_INFO(node_->get_logger(), "📥 Uploading mission with %zu waypoints:", waypoints.size());
    for (size_t i = 0; i < waypoints.size(); ++i) {
        const auto& wp = waypoints[i];
        RCLCPP_INFO(node_->get_logger(), "  Waypoint %zu: lat=%.6f, lon=%.6f, alt=%.6f, yaw=%.6f, radius=%.2f",
                   i, wp.latitude, wp.longitude, wp.altitude, wp.yaw, wp.acceptance_radius);
    }

    // Store mission locally
    current_mission_ = waypoints;
    delegated_ = false;
    mission_status_.mission_paused = false;
    cruise_speed_ = (cruise_speed > 0.0f) ? cruise_speed : DEFAULT_CRUISE_SPEED;
    RCLCPP_INFO(node_->get_logger(), "[%s][Mission] Cruise speed %.1f m/s (requested %.1f)", namespace_.c_str(), cruise_speed_, cruise_speed);
    mission_status_.mission_id = mission_id;
    mission_status_.total_items = waypoints.size();
    mission_status_.mission_valid = true;
    mission_status_.mission_running = false;
    mission_status_.mission_finished = false;
    mission_status_.mission_failed = false;
    mission_status_.failure_reason.clear();
    mission_status_.current_item = 0;
    mission_status_.mission_progress = 0.0f;

    // Debug: Verify storage by reading back
    RCLCPP_INFO(node_->get_logger(), "💾 Mission stored locally - verifying storage:");
    for (size_t i = 0; i < current_mission_.size(); ++i) {
        const auto& wp = current_mission_[i];
        RCLCPP_INFO(node_->get_logger(), "  Stored waypoint %zu: lat=%.6f, lon=%.6f, alt=%.6f, yaw=%.6f, radius=%.2f",
                   i, wp.latitude, wp.longitude, wp.altitude, wp.yaw, wp.acceptance_radius);
    }

    RCLCPP_INFO(node_->get_logger(), "Mission upload succeeded: %zu waypoints, ID: %u",
                waypoints.size(), mission_id);

    return true;
}

bool MissionManager::pause_mission() {
    std::lock_guard<std::mutex> lock(status_mutex_);

    if (!mission_status_.mission_running) {
        RCLCPP_WARN(node_->get_logger(), "No active mission to pause");
        return false;
    }

    mission_status_.mission_running = false;
    mission_status_.mission_paused = true;

    RCLCPP_INFO(node_->get_logger(), "[%s][Mission] Paused at item %u%s", namespace_.c_str(),
                mission_status_.current_item, delegated_ ? " (PATROL)" : "");
    return true;
}

bool MissionManager::stop_mission() {
    std::lock_guard<std::mutex> lock(status_mutex_);

    if (!mission_status_.mission_running && !mission_status_.mission_valid) {
        RCLCPP_WARN(node_->get_logger(), "No mission to stop");
        return false;
    }

    mission_status_.mission_running = false;
    mission_status_.mission_finished = true;
    mission_status_.mission_paused = false;

    RCLCPP_INFO(node_->get_logger(), "[%s][Mission] Stopped", namespace_.c_str());
    return true;
}

void MissionManager::fail_mission(const std::string& reason, bool request_hold) {
    std::unique_lock<std::mutex> lock(status_mutex_);
    fail_mission_locked(reason, request_hold, lock);
}

// request_hold=true only where PX4 has not already handled the failure (e.g. PATROL never engaged or arming
// rejected). When drone_patrol aborts on timeout, PX4 leaves PATROL, or the heartbeat is lost, PX4/drone_patrol
// is already in charge and drone_core must not command anything.
void MissionManager::fail_mission_locked(const std::string& reason, bool request_hold, std::unique_lock<std::mutex>& lock) {
    if (!mission_status_.mission_running) {
        return;
    }
    mission_status_.mission_running = false;
    mission_status_.mission_finished = false;
    mission_status_.mission_failed = true;
    mission_status_.failure_reason = reason;
    RCLCPP_ERROR(node_->get_logger(), "[%s][Mission] FAILED at item %u: %s", namespace_.c_str(),
                 mission_status_.current_item, reason.c_str());
    auto handler = failure_handler_;
    lock.unlock();
    if (request_hold && handler) {
        handler(reason);
    }
}

bool MissionManager::clear_mission() {
    std::lock_guard<std::mutex> lock(status_mutex_);

    // Clear local mission data
    current_mission_.clear();
    delegated_ = false;
    delegated_engaged_ = false;
    mission_status_ = MissionStatus();  // Reset to default state

    RCLCPP_INFO(node_->get_logger(), "Mission cleared");
    return true;
}

MissionStatus MissionManager::get_mission_status() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return mission_status_;
}

// ---------------------------------------------------------------------------------------------------------------
// delegation to the PX4 external mode PATROL (drone_patrol, px4-ros2-interface-lib release/1.18)
// ---------------------------------------------------------------------------------------------------------------
bool MissionManager::start_delegated(bool resume, float origin_alt_amsl, float mpc_xy_cruise,
                                     drone_interfaces::msg::PatrolPlan& plan, std::string& why) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!mission_status_.mission_valid || current_mission_.empty()) {
        why = "no valid mission uploaded";
        return false;
    }
    if (mission_status_.mission_running) {
        why = "mission already running";
        return false;
    }
    if (resume && mission_status_.mission_finished) {
        why = "mission already finished";
        return false;
    }
    const uint16_t start = resume ? mission_status_.current_item : 0;
    if (start >= current_mission_.size()) {
        why = "nothing left to fly";
        return false;
    }
    plan = drone_interfaces::msg::PatrolPlan();
    plan.stamp = node_->get_clock()->now();
    plan.mission_id = mission_status_.mission_id;
    plan.plan_seq = ++plan_seq_;
    plan.start_item = start;
    plan.cruise_speed = cruise_speed_;
    plan.effective_cruise_speed = (std::isfinite(mpc_xy_cruise) && mpc_xy_cruise > 0.0f)
                                      ? std::min(cruise_speed_, mpc_xy_cruise) : cruise_speed_;
    plan.max_vertical_speed = MAX_VERTICAL_SPEED;
    plan.timeout_multiplier = WAYPOINT_TIMEOUT_MULTIPLIER;
    for (const auto& wp : current_mission_) {
        drone_interfaces::msg::PatrolPoint p;
        p.command = wp.command;
        p.x = static_cast<float>(wp.latitude);    // local X (North, m)
        p.y = static_cast<float>(wp.longitude);   // local Y (East, m)
        p.z = wp.altitude;                        // local Z (NED, negative up)
        p.yaw = wp.yaw;
        p.acceptance_radius = wp.acceptance_radius > 0.0f ? wp.acceptance_radius : WAYPOINT_ACCEPTANCE_RADIUS;
        p.hold_time = wp.hold_time;
        plan.points.push_back(p);
    }
    plan.takeoff_altitude_amsl = std::isfinite(origin_alt_amsl) ? origin_alt_amsl - plan.points[start].z : NAN;
    delegated_ = true;
    delegated_engaged_ = false;
    mission_status_.current_item = start;
    mission_status_.mission_running = true;
    mission_status_.mission_paused = false;
    mission_status_.mission_finished = false;
    mission_status_.mission_failed = false;
    mission_status_.failure_reason.clear();
    mission_start_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(node_->get_logger(), "[%s][Mission] %s mission %u via PATROL from item %u (plan %u, %.1f m/s)",
                namespace_.c_str(), resume ? "Resuming" : "Starting", plan.mission_id, start, plan.plan_seq, cruise_speed_);
    return true;
}

void MissionManager::apply_patrol_status(const drone_interfaces::msg::PatrolStatus& s) {
    std::unique_lock<std::mutex> lock(status_mutex_);
    if (!delegated_ || s.plan_seq != plan_seq_ || s.mission_id != mission_status_.mission_id) {
        return;
    }
    if (!mission_status_.mission_running) {
        // paused/stopped/failed/finished: PATROL's DEACTIVATED is expected, and a restarted drone_patrol
        // re-reads the latched plan (transient_local) and reports its start item again: ignore both,
        // so current_item stays where the mission ended or paused.
        return;
    }
    if (s.current_item <= mission_status_.total_items) {
        mission_status_.current_item = s.current_item;
        if (mission_status_.total_items > 0) {
            mission_status_.mission_progress = static_cast<float>(s.current_item) / mission_status_.total_items;
        }
    }
    if (s.state == "TAKEOFF" || s.state == "PATROL" || s.state == "RTL" || s.state == "LAND" ||
        s.state == "DEACTIVATED") {
        delegated_engaged_ = true;
    }
    if (s.mission_failed) {
        fail_mission_locked("PATROL: " + s.failure_reason, false, lock);   // drone_patrol handles fallback (Hold/Land/Descend)
    } else if (s.mission_finished) {
        mission_status_.mission_running = false;
        mission_status_.mission_finished = true;
        mission_status_.mission_progress = 1.0f;
        RCLCPP_INFO(node_->get_logger(), "[%s][Mission] PATROL finished at item %u (%s)", namespace_.c_str(),
                    s.current_item, s.state.c_str());
    } else if (delegated_engaged_ && s.state == "DEACTIVATED") {
        // PX4 left PATROL. A user switch to Hold (e.g. from a GCS) pauses the mission; any other
        // mode change or a failsafe ends it. PX4 is in charge either way: command nothing.
        if (s.failure_reason == "mode changed" && drone_state_ &&
            drone_state_->get_nav_state() == NavState::AUTO_LOITER) {
            mission_status_.mission_running = false;
            mission_status_.mission_paused = true;
            RCLCPP_INFO(node_->get_logger(), "[%s][Mission] PX4 switched PATROL -> Hold: paused at item %u",
                        namespace_.c_str(), mission_status_.current_item);
        } else {
            fail_mission_locked("PX4 left PATROL (" + s.failure_reason + ")", false, lock);
        }
    }
}

void MissionManager::check_delegated(bool heartbeat_fresh) {
    std::unique_lock<std::mutex> lock(status_mutex_);
    if (!delegated_ || !mission_status_.mission_running) {
        return;
    }
    if (!heartbeat_fresh) {
        // PX4 detects the dead mode itself (3 x 300 ms, externalChecks.hpp:72-74) and fails safe; just record it.
        fail_mission_locked("PATROL heartbeat lost (drone_patrol not running)", false, lock);
        return;
    }
    const float waited = std::chrono::duration<float>(std::chrono::steady_clock::now() - mission_start_time_).count();
    if (!delegated_engaged_ && waited > PATROL_ENGAGE_TIMEOUT_S) {
        fail_mission_locked("PX4 did not hand the mission to PATROL within 5 s of START", true, lock);
    }
}

} // namespace drone_core
