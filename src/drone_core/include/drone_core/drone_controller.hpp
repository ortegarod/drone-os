/**
 * @file drone_controller.hpp
 * @brief Defines the DroneController class for managing drone operations and state
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include "drone_core/drone_agent.hpp"
#include "drone_core/offboard_control.hpp"
#include "drone_core/mission_manager.hpp"
#include "drone_core/safety_helpers.hpp"
#include <map>
#include <memory>
#include <chrono>
#include "drone_core/utils/state_enums.hpp" // Used for state enums and potentially Command struct
#include "drone_core/drone_state.hpp" // Used for DroneState member
#include <std_srvs/srv/trigger.hpp> // Used for Trigger services
#include <vector> // Potentially used internally or by included headers
#include <cmath> // Used for std::isnan in cpp, potentially by included headers
#include <drone_interfaces/srv/set_position.hpp> // Used for SetPosition service
#include <drone_interfaces/srv/get_state.hpp> // Used for GetState service
#include <drone_interfaces/srv/upload_mission.hpp> // Used for mission services
#include <drone_interfaces/srv/mission_control.hpp>
#include <drone_interfaces/srv/get_mission_status.hpp>
#include <drone_interfaces/srv/takeoff.hpp>
#include <drone_interfaces/srv/goto_location.hpp>
#include <drone_interfaces/srv/orbit.hpp>
#include <drone_interfaces/msg/patrol_plan.hpp>
#include <drone_interfaces/msg/patrol_status.hpp>
#include <drone_interfaces/msg/lz_status.hpp>
#include <drone_interfaces/msg/traffic_avoidance.hpp>
#include <drone_interfaces/msg/traffic_conflict.hpp>
#include <drone_interfaces/msg/traffic_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>
#include <set>

/**
 * @class DroneController
 * @brief Manages the state and control of a single drone
 *
 * This class handles the core functionality for controlling a drone.
 *
 */
class DroneController {
public:
    /**
     * @brief Construct a new DroneController object
     * @param node Pointer to the ROS2 node
     * @param name Name of the drone
     * @param px4_namespace PX4 namespace for communication
     * @param mav_sys_id MAVLink System ID of the target PX4
     */
    DroneController(rclcpp::Node* node, const std::string& name, const std::string& px4_namespace, int mav_sys_id);

    /**
     * @brief Destroy the Drone Controller object
     * Cleans up resources, like joining the agent thread.
     */
    ~DroneController();

    /**
     * @brief Live PX4 parameter, as read from PX4 by the companion probe (capabilities "px4_params").
     * @return false when PX4 did not report it or the companion data is stale (> 15 s, kCompanionMaxAgeS).
     */
    bool px4_param(const std::string& name, double& value) const;

    /**
     * @brief Command the drone to takeoff
     */
    void takeoff();

    /**
     * @brief Set target position and yaw
     * @param x Target x position in meters
     * @param y Target y position in meters
     * @param z Target z position in meters
     * @param yaw Target yaw angle in radians
     */
    void set_position(float x, float y, float z, float yaw);

    /**
     * @brief Get the currently tracked navigation state.
     * @return The current NavState enum value.
     */
    NavState get_nav_state() const;

    /**
     * @brief Get the currently tracked arming state.
     * @return The current ArmingState enum value.
     */
    ArmingState get_arming_state() const;

    /** Non-empty refusal message when an active traffic-avoidance episode locks out job/flight commands. */
    std::string traffic_lockout_reason(const std::string& what) const;

private:
    rclcpp::Node* node_;                    ///< Pointer to ROS2 node
    std::string name_;                      ///< Name of the drone
    std::string ns_;                        ///< PX4 namespace

    // Core Components
    std::unique_ptr<DroneAgent> drone_agent_;    ///< Command relay for PX4 communication
    std::unique_ptr<OffboardControl> offboard_control_;    ///< Offboard control manager
    std::unique_ptr<DroneState> drone_state_;       ///< Drone state tracker
    std::unique_ptr<drone_core::MissionManager> mission_manager_;  ///< Mission planning and execution

    // ROS 2 Services (Added)
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr takeoff_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disarm_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr set_offboard_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr set_position_mode_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_to_launch_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr flight_termination_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr kill_service_;
    rclcpp::Service<drone_interfaces::srv::SetPosition>::SharedPtr set_position_service_; // Added SetPosition service
    rclcpp::Service<drone_interfaces::srv::GetState>::SharedPtr get_state_service_; // Added GetState service

    // Mission Services
    rclcpp::Service<drone_interfaces::srv::UploadMission>::SharedPtr upload_mission_service_;
    rclcpp::Service<drone_interfaces::srv::MissionControl>::SharedPtr mission_control_service_;
    rclcpp::Service<drone_interfaces::srv::GetMissionStatus>::SharedPtr get_mission_status_service_;

    // TODO: Add services for RTL, SetBehavior, etc. later

    // After an RTL/LAND, PX4 restores the previous mode (OFFBOARD) on disarm even though no
    // setpoints are streaming. This 1 Hz check puts a disarmed vehicle in that state back into Hold.
    void post_flight_check();
    rclcpp::TimerBase::SharedPtr post_flight_timer_;
    int offboard_idle_ticks_{0};
    int offboard_disarmed_ticks_{0};  // seconds the setpoint stream has run while disarmed

    // Hard rule: once PX4 leaves OFFBOARD (failsafe, RC, GCS, anything), stop publishing
    // manual offboard setpoints so PX4's own mode (e.g. RTL) is never fought.
    void offboard_guard_check();
    rclcpp::TimerBase::SharedPtr offboard_guard_timer_;
    NavState last_nav_state_{NavState::UNKNOWN};

    // Service Callbacks (Added)
    void takeoff_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                          const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    // Added SetPosition service callback declaration
    void set_position_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                               const std::shared_ptr<drone_interfaces::srv::SetPosition::Request> request,
                               std::shared_ptr<drone_interfaces::srv::SetPosition::Response> response);

    // Added GetState service callback declaration
    void get_state_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                           const std::shared_ptr<drone_interfaces::srv::GetState::Request> request,
                           std::shared_ptr<drone_interfaces::srv::GetState::Response> response);

    // Mission service callbacks
    void upload_mission_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                                const std::shared_ptr<drone_interfaces::srv::UploadMission::Request> request,
                                std::shared_ptr<drone_interfaces::srv::UploadMission::Response> response);

    void mission_control_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                                 const std::shared_ptr<drone_interfaces::srv::MissionControl::Request> request,
                                 std::shared_ptr<drone_interfaces::srv::MissionControl::Response> response);

    void get_mission_status_callback(const std::shared_ptr<rmw_request_id_t> request_header,
                                    const std::shared_ptr<drone_interfaces::srv::GetMissionStatus::Request> request,
                                    std::shared_ptr<drone_interfaces::srv::GetMissionStatus::Response> response);

    // --- PX4-native actions (drone_controller_px4.cpp). Deferred-response services: the reply is sent
    // when PX4 acknowledges, so callers get PX4's verdict without blocking the executor. ---
    rclcpp::Service<drone_interfaces::srv::Takeoff>::SharedPtr takeoff_to_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_service_;
    rclcpp::Service<drone_interfaces::srv::GotoLocation>::SharedPtr goto_location_service_;
    rclcpp::Service<drone_interfaces::srv::Orbit>::SharedPtr orbit_service_;
    std::mutex timers_mutex_;
    std::vector<rclcpp::TimerBase::SharedPtr> oneshot_timers_;
    void create_px4_action_services();
    void create_ack_trigger_services();
    void release_control_to_px4(const char* why);  // stop mission + offboard stream before a PX4 mode takes over
    void run_after(std::chrono::milliseconds delay, std::function<void()> fn);

    // --- PX4 external mode PATROL (drone_patrol) ---
    rclcpp::Publisher<drone_interfaces::msg::PatrolPlan>::SharedPtr patrol_plan_pub_;
    rclcpp::Subscription<drone_interfaces::msg::PatrolStatus>::SharedPtr patrol_status_sub_;
    mutable std::mutex patrol_mutex_;
    drone_interfaces::msg::PatrolStatus patrol_status_;
    std::chrono::steady_clock::time_point patrol_rx_{};
    int external_stuck_ticks_{0};
    static constexpr double PATROL_HEARTBEAT_TIMEOUT_S = 1.0;
    void setup_patrol_link();
    bool patrol_fresh(drone_interfaces::msg::PatrolStatus* out = nullptr) const;  // heartbeat < 1 s old
    bool patrol_available(uint8_t& nav_state) const;  // fresh + registered with PX4

    // --- drone_patrol / drone_landing dying in flight (safety::onboard_nodes_lost) ---
    rclcpp::Subscription<drone_interfaces::msg::LzStatus>::SharedPtr lz_status_sub_;
    rclcpp::TimerBase::SharedPtr onboard_watch_timer_;
    std::chrono::steady_clock::time_point lz_rx_{};             // patrol_mutex_
    std::chrono::steady_clock::time_point onboard_watch_since_{};
    std::vector<std::pair<std::string, std::string>> onboard_nodes_lost_;   // patrol_mutex_; capabilities carry it
    void onboard_node_watch();
    double patrol_age_s() const;    // since drone_patrol's last status (since drone_core started if never)
    double landing_age_s() const;   // same for drone_landing's lz_status
    // drone_landing's lz_status (2 Hz) judged like drone_patrol's heartbeat: fresh if < PATROL_HEARTBEAT_TIMEOUT_S old.
    // PX4 drops its LZ_CHECK mode and DAA_LANDING check about 1 s into a stall (3 missed 300 ms requests).
    bool landing_fresh(bool* seen = nullptr) const;
    // Freshness the last published capabilities carried (publish_capabilities sets them): onboard_node_watch publishes
    // when it differs, whichever timer published the previous state.
    bool patrol_fresh_last_{false};
    bool landing_fresh_last_{false};

    // --- /<drone>/capabilities (std_msgs/String, JSON, transient_local) ---
    using CompanionStatus = drone_core::safety::CompanionData;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr capabilities_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr companion_status_sub_;
    rclcpp::TimerBase::SharedPtr capabilities_timer_;
    mutable std::mutex companion_mutex_;
    CompanionStatus companion_status_;
    std::chrono::steady_clock::time_point last_companion_reject_log_{};
    bool companion_topic_seen_{false};
    std::string capabilities_last_;                       // last published content (without stamp)
    std::chrono::steady_clock::time_point capabilities_sent_{};
    std::string drone_core_image_digest_;
    std::string state_dir_;
    std::string px4_companion_path_;
    mutable std::string px4_params_cache_json_;              // px4_param(): last parsed px4_params (companion_mutex_)
    mutable std::map<std::string, double> px4_params_cache_;
    long long px4_companion_mtime_ns_{-1};
    // --- Onboard detect-and-avoid decision, execution, episode recovery, and lockout ---
    struct TrafficCommandContext {
        uint32_t icao_address = 0;
        std::string callsign;
        std::string prev_nav_state;
        float range_m = NAN;
        float rel_alt_m = NAN;
        uint8_t alt_datum = drone_interfaces::msg::TrafficConflict::DATUM_UNKNOWN;
        bool from_warning = true;
    };
    rclcpp::Subscription<drone_interfaces::msg::TrafficStatus>::SharedPtr traffic_status_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr geofence_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr bvlos_mode_sub_;
    rclcpp::Publisher<drone_interfaces::msg::TrafficAvoidance>::SharedPtr traffic_avoidance_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr traffic_override_service_;
    rclcpp::TimerBase::SharedPtr traffic_episode_timer_;
    mutable std::mutex traffic_mutex_;
    uint64_t traffic_episode_gen_{0};
    bool traffic_episode_active_{false};
    bool traffic_episode_recovering_{false};
    bool traffic_manoeuvre_accepted_{false};
    bool traffic_command_in_progress_{false};
    uint8_t traffic_episode_action_{drone_interfaces::msg::TrafficAvoidance::ACTION_NONE};
    uint32_t traffic_episode_icao_{0};
    std::string traffic_episode_callsign_;
    std::chrono::steady_clock::time_point traffic_clear_since_{};
    bool traffic_starter_clear_ok_{false};
    std::set<uint32_t> traffic_overridden_icaos_;
    std::set<uint32_t> traffic_latest_warning_icaos_;
    std::map<uint32_t, std::string> traffic_alerted_reasons_;  // icao -> last PHASE_ALERT_ONLY reason
    bool traffic_status_received_{false};
    drone_interfaces::msg::TrafficStatus traffic_last_status_;
    std::chrono::steady_clock::time_point traffic_status_rx_{};
    std::chrono::steady_clock::time_point traffic_airborne_since_{};
    bool traffic_surveillance_lost_{false};
    std::chrono::steady_clock::time_point traffic_surveillance_lost_since_{};
    bool traffic_surveillance_alert_sent_{false};
    bool traffic_surveillance_rtl_sent_{false};
    bool traffic_px4_unknown_logged_{false};  // "episode kept, PX4 landed state unknown" logged for this outage
    bool geofence_floor_known_{false};
    float geofence_floor_m_{NAN};
    bool bvlos_mode_topic_{false};
    void setup_traffic_override();
    void on_traffic_status(const drone_interfaces::msg::TrafficStatus& msg);
    void on_geofence_status_json(const std::string& raw);
    void traffic_periodic_check();
    void clear_traffic_episode(const char* why);
    std::string landed_state_unknown(LandingState landing) const;  // why the landed state is UNKNOWN, "" if known
    static std::string episode_end_on_ground(bool armed, LandingState landing);
    void publish_traffic_avoidance(uint8_t phase, uint8_t action, uint8_t result,
                                   float target_alt_amsl_m, const std::string& reason,
                                   const TrafficCommandContext& ctx);
    void send_traffic_manoeuvre(uint64_t gen, uint8_t phase, uint8_t action,
                                float target_alt_amsl_m, const TrafficCommandContext& ctx,
                                const std::string& reason);
    void fail_or_escalate_traffic_manoeuvre(uint64_t gen, uint8_t phase, uint8_t action,
                                            float report_target, const TrafficCommandContext& ctx,
                                            const std::string& reason, uint8_t fail_res,
                                            const std::string& fail_desc);
    void setup_capabilities();
    void refresh_px4_params();
    void apply_companion_json(const std::string& raw, bool from_file = false, double wall_now_s = 0.0);
    void log_companion_reject_throttled(const std::string& reason, std::chrono::steady_clock::time_point now_steady);
    struct OnboardFreshness {
        bool patrol = false;
        bool landing = false;
        bool landing_seen = false;
    };
    std::string capabilities_json(const OnboardFreshness& fresh, bool with_stamp, bool fingerprint_mode = false) const;
    void publish_capabilities(bool force);
    // one job per drone; empty when a new mission (upload/START) may replace the current one
    std::string busy_reason(const char* what) const;
    // "" when `what` may fly from the current state, else the refusal reason (PX4 landed state, DroneState table)
    std::string airborne_problem(const std::string& what) const;   // goto/orbit: armed and AIRBORNE
    std::string takeoff_problem(const std::string& what) const;    // takeoff_to: disarmed and LANDED
    // "" when `height_m` above Home is within DroneOS's 120 m bound and PX4's live GF_MAX_VER_DIST (when > 0)
    std::string height_limit_problem(const std::string& what, float height_m) const;
    // The horizontal speed PX4 will fly for a DO_REPOSITION speed request, as text for the reply
    std::string effective_speed_note(float requested_mps) const;
    bool patrol_start(bool is_start, std::string& message);
    void send_hold(const std::string& why);
    // Disarmed in a mode PX4 won't arm in (safety::px4_mode_prevents_arming): select Hold, wait until
    // vehicle_status shows it, then run `next`. Otherwise run `next` at once. `fail` gets the reason if PX4 refuses.
    void leave_no_arm_mode(const std::string& what, std::function<void(bool, const std::string&)> fail,
                           std::function<void()> next);
    // "" unless `land` would only park a disarmed, grounded vehicle in Land mode (where PX4 refuses to arm)
    std::string land_on_ground_problem() const;
    void external_mode_recovery();
    int command_effect_seen(const px4_msgs::msg::VehicleCommand& cmd) const;  // see DroneAgent::EffectChecker
    static std::string ack_to_string(uint8_t result);

    void takeoff_to_callback(rclcpp::Service<drone_interfaces::srv::Takeoff>::SharedPtr service,
                             const std::shared_ptr<rmw_request_id_t> header,
                             const std::shared_ptr<drone_interfaces::srv::Takeoff::Request> request);
    void takeoff_to_ready(const std::function<void(bool, const std::string&)>& reply,
                          const std::shared_ptr<drone_interfaces::srv::Takeoff::Response>& resp, float requested_altitude);
    void takeoff_to_send(const std::function<void(bool, const std::string&)>& reply,
                         const std::shared_ptr<drone_interfaces::srv::Takeoff::Response>& resp,
                         float requested_altitude, float alt);
    void hold_callback(rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service,
                       const std::shared_ptr<rmw_request_id_t> header,
                       const std::shared_ptr<std_srvs::srv::Trigger::Request> request);
    void goto_location_callback(rclcpp::Service<drone_interfaces::srv::GotoLocation>::SharedPtr service,
                                const std::shared_ptr<rmw_request_id_t> header,
                                const std::shared_ptr<drone_interfaces::srv::GotoLocation::Request> request);
    void orbit_callback(rclcpp::Service<drone_interfaces::srv::Orbit>::SharedPtr service,
                        const std::shared_ptr<rmw_request_id_t> header,
                        const std::shared_ptr<drone_interfaces::srv::Orbit::Request> request);
};
