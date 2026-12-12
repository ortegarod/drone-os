#pragma once

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/waypoint.hpp>
#include <drone_interfaces/srv/upload_mission.hpp>
#include <drone_interfaces/srv/mission_control.hpp>
#include <drone_interfaces/srv/get_mission_status.hpp>
#include <drone_interfaces/msg/patrol_plan.hpp>
#include <drone_interfaces/msg/patrol_status.hpp>
#include <vector>
#include <chrono>
#include <functional>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

// Forward declaration for DroneState
class DroneState;

namespace drone_core {

bool validate_mission(const std::vector<drone_interfaces::msg::Waypoint>& waypoints, std::string& why);

struct MissionStatus {
    bool mission_valid = false;
    bool mission_finished = false;
    bool mission_running = false;
    uint16_t current_item = 0;
    uint16_t total_items = 0;
    uint32_t mission_id = 0;
    float mission_progress = 0.0f;
    bool mission_failed = false;      // aborted: PATROL leg timeout, PX4 rejected/left PATROL, PATROL heartbeat lost, not handed to PATROL within 5 s
    std::string failure_reason;
    bool mission_paused = false;      // PAUSE / Hold while running; RESUME continues from current_item
};

class MissionManager {
public:
    MissionManager(rclcpp::Node* node, const std::string& drone_namespace);
    ~MissionManager();

    // Set drone state reference for mode feedback
    void set_drone_state(::DroneState* drone_state);

    // Supported MAVLink frame and mission commands
    static constexpr uint8_t MAV_FRAME_LOCAL_NED = 1;
    static constexpr uint16_t VEHICLE_CMD_NAV_WAYPOINT = 16;
    static constexpr uint16_t VEHICLE_CMD_NAV_RETURN_TO_LAUNCH = 20;
    static constexpr uint16_t VEHICLE_CMD_NAV_LAND = 21;

    // Core mission operations
    bool upload_mission(const std::vector<drone_interfaces::msg::Waypoint>& waypoints, uint32_t& mission_id,
                        float cruise_speed, std::string& why);
    /** Cruise speed applied to the current mission (m/s). */
    float get_cruise_speed() const { std::lock_guard<std::mutex> l(status_mutex_); return cruise_speed_; }
    bool pause_mission();
    bool stop_mission();
    // Abort a running mission as FAILED (mission_running=false, mission_finished=false, mission_failed=true)
    // and ask the controller to hold. Safe to call from any timer callback; no-op if not running.
    void fail_mission(const std::string& reason, bool request_hold);
    void set_failure_handler(std::function<void(const std::string&)> handler) { failure_handler_ = handler; }
    bool clear_mission();

    // Mission status
    MissionStatus get_mission_status() const;
    bool is_mission_active() const { return mission_status_.mission_running; }

    // --- mission flown by the PX4 external mode PATROL (drone_patrol) ---
    // Marks the mission running/delegated and fills the plan to publish. resume=true continues from current_item.
    // origin_alt_amsl (EKF local origin, m AMSL): NaN when airborne (no takeoff); else takeoff altitude =
    // origin_alt_amsl - z of the first item. mpc_xy_cruise: PX4's live MPC_XY_CRUISE (m/s), NaN when not reported.
    bool start_delegated(bool resume, float origin_alt_amsl, float mpc_xy_cruise, drone_interfaces::msg::PatrolPlan& plan,
                         std::string& why);
    // Mirror drone_patrol's progress into mission_status_ (only for the plan we sent).
    void apply_patrol_status(const drone_interfaces::msg::PatrolStatus& s);
    // 1 Hz: fail if PX4 never handed the mission to PATROL within 5 s, or if PATROL's heartbeat is lost.
    void check_delegated(bool heartbeat_fresh);
    bool is_delegated() const { std::lock_guard<std::mutex> l(status_mutex_); return delegated_; }

private:
    // ROS 2 node reference
    rclcpp::Node* node_;
    std::string namespace_;

    // Mission state tracking
    mutable std::mutex status_mutex_;
    MissionStatus mission_status_;
    std::vector<drone_interfaces::msg::Waypoint> current_mission_;
    uint32_t next_mission_id_;

    // Mission execution via PATROL
    ::DroneState* drone_state_;
    std::function<void(const std::string&)> failure_handler_;
    bool delegated_{false};           // current run is flown by PATROL
    bool delegated_engaged_{false};   // PATROL reported TAKEOFF/PATROL for our plan
    uint32_t plan_seq_{0};
    std::chrono::steady_clock::time_point mission_start_time_;
    static constexpr float PATROL_ENGAGE_TIMEOUT_S = 5.0f;
    void fail_mission_locked(const std::string& reason, bool request_hold, std::unique_lock<std::mutex>& lock);
    static constexpr float WAYPOINT_ACCEPTANCE_RADIUS = 2.0f; // meters
    // Legs are flown with PX4 GotoSetpoint (PX4 does the jerk-limited smoothing).
    static constexpr float DEFAULT_CRUISE_SPEED = 5.0f;
    static constexpr float MIN_CRUISE_SPEED = 1.0f;
    // DroneOS's own cap on a requested patrol speed (a request above it is refused). PX4 further limits the Goto
    // speed to its live MPC_XY_CRUISE (GotoControl.cpp:166-172): see PatrolPlan.effective_cruise_speed.
    static constexpr float MAX_CRUISE_SPEED = 10.0f;
    static constexpr float MAX_VERTICAL_SPEED = 2.0f; // m/s, Goto max_vertical_speed (PX4 clamps to MPC_Z_V_AUTO_UP/DN)
    float cruise_speed_{DEFAULT_CRUISE_SPEED};
    static constexpr float WAYPOINT_TIMEOUT_MULTIPLIER = 2.0f; // Timeout = 2x expected time
};

} // namespace drone_core
