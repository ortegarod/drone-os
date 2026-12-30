/**
 * @file drone_controller.cpp
 * @brief Implementation of the DroneController class
 */

#include "drone_core/drone_controller.hpp"
#include <px4_msgs/srv/vehicle_command.hpp>
#include <functional> // Required for std::bind
#include <cmath> // For std::sqrt, std::isnan
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <yaml-cpp/yaml.h>
#include "drone_core_version.hpp"

// Reported in /<drone>/capabilities. Package version + compile time of this file (UTC in the container).
#ifndef DRONE_CORE_BUILD
#define DRONE_CORE_BUILD "drone_core 0.0.1, compiled " __DATE__ " " __TIME__
#endif
#ifndef DRONE_CORE_GIT_SHA
#define DRONE_CORE_GIT_SHA "unknown"
#endif

using namespace px4_msgs::msg;
using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;

/**
 * @brief Constructs a new DroneController instance
 *
 * Initializes the drone controller with ROS2 publishers and sets up initial state.
 * The drone starts in a connected state, ready for commands.
 *
 * @param node Pointer to the ROS2 node
 * @param name Name of the drone
 * @param px4_namespace PX4 namespace for communication
 * @param mav_sys_id MAVLink System ID of the target PX4
 */
DroneController::DroneController(rclcpp::Node* node, const std::string& name, const std::string& px4_namespace, int mav_sys_id)
    : node_(node), name_(name), ns_(px4_namespace)
{
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Constructing...", name_.c_str());
    drone_agent_ = std::make_unique<DroneAgent>(node_, ns_, name_, mav_sys_id);
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] DroneAgent created.", name_.c_str());
    offboard_control_ = std::make_unique<OffboardControl>(node_, ns_);
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] OffboardControl created.", name_.c_str());
    drone_state_ = std::make_unique<DroneState>(node_, ns_, name_); // Re-enabled DroneState
    drone_state_->set_px4_param_source(
        [this](const std::string& param, double& value) { return px4_param(param, value); });
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] DroneState created.", name_.c_str());

    mission_manager_ = std::make_unique<drone_core::MissionManager>(node_, name_);
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] MissionManager created.", name_.c_str());

    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Drone components initialized. Creating services...", name_.c_str());

    takeoff_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "/" + name_ + "/takeoff",
        std::bind(&DroneController::takeoff_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), takeoff_service_->get_service_name());

    // Create SetPosition service
    set_position_service_ = node_->create_service<drone_interfaces::srv::SetPosition>(
        "/" + name_ + "/set_position",
        std::bind(&DroneController::set_position_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), set_position_service_->get_service_name());

    // Create GetState service
    get_state_service_ = node_->create_service<drone_interfaces::srv::GetState>(
        "/" + name_ + "/get_state",
        std::bind(&DroneController::get_state_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), get_state_service_->get_service_name());

    // Create Mission services
    upload_mission_service_ = node_->create_service<drone_interfaces::srv::UploadMission>(
        "/" + name_ + "/upload_mission",
        std::bind(&DroneController::upload_mission_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), upload_mission_service_->get_service_name());

    mission_control_service_ = node_->create_service<drone_interfaces::srv::MissionControl>(
        "/" + name_ + "/mission_control",
        std::bind(&DroneController::mission_control_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), mission_control_service_->get_service_name());

    get_mission_status_service_ = node_->create_service<drone_interfaces::srv::GetMissionStatus>(
        "/" + name_ + "/get_mission_status",
        std::bind(&DroneController::get_mission_status_callback, this, _1, _2, _3));
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Offering service: %s", name_.c_str(), get_mission_status_service_->get_service_name());

    create_px4_action_services();
    create_ack_trigger_services();

    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] All services created.", name_.c_str());

    // Set drone state reference in mission manager for mode feedback
    mission_manager_->set_drone_state(drone_state_.get());
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Mission manager configured with drone state feedback.", name_.c_str());

    // Mission failure where drone_core must recover PX4 (PATROL never engaged or arming rejected): command Hold.
    mission_manager_->set_failure_handler([this](const std::string& reason) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Mission failed (%s); switching to Hold.", name_.c_str(), reason.c_str());
        drone_agent_->sendVehicleCommandFull(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 4.0f, 3.0f, NAN, NAN, NAN, NAN,
            [this](uint8_t result) {
                if (result != 0) {
                    RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Hold after mission failure rejected (%u)", name_.c_str(), result);
                }
            });
    });

    setup_patrol_link();
    setup_capabilities();
    setup_traffic_override();
    drone_agent_->set_effect_checker([this](const px4_msgs::msg::VehicleCommand& cmd) { return command_effect_seen(cmd); });
    post_flight_timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() { post_flight_check(); });
    offboard_guard_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this]() { offboard_guard_check(); });
}

void DroneController::offboard_guard_check() {
    const NavState nav = get_nav_state();
    // Only act on a real OFFBOARD -> other transition. Before PX4 first enters OFFBOARD (set_offboard
    // pre-streams for ~1 s), the stream must keep running.
    if (last_nav_state_ == NavState::OFFBOARD && nav != NavState::OFFBOARD && nav != NavState::UNKNOWN) {
        if (offboard_control_->is_active()) {
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] PX4 left OFFBOARD; stopping offboard setpoints.", name_.c_str());
            offboard_control_->stop();
        }
    }
    // In flight, stale local position (no PX4 data > 1 s) means drone_core is steering blind: stop the manual
    // offboard stream so PX4's offboard-loss failsafe (COM_OBL_RC_ACT) takes over. On the ground, do nothing.
    if (get_arming_state() == ArmingState::ARMED && drone_state_->is_local_position_stale()) {
        if (offboard_control_->is_active()) {
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Local position stale (>1 s) in flight; stopping offboard setpoints.", name_.c_str());
            offboard_control_->stop();
        }
    }
    if (nav != NavState::UNKNOWN) {
        last_nav_state_ = nav;
    }
}

void DroneController::post_flight_check() {
    mission_manager_->check_delegated(patrol_fresh());
    external_mode_recovery();
    // A setpoint stream that has run for 5 s without the vehicle arming (e.g. set_offboard followed by a
    // rejected arm) is stopped, so a later arm can never fly off toward a stale target.
    if (get_arming_state() == ArmingState::DISARMED && offboard_control_->is_active()) {
        if (++offboard_disarmed_ticks_ >= 5) {
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Offboard stream running 5 s while disarmed; stopping it.", name_.c_str());
            offboard_control_->stop();
            offboard_disarmed_ticks_ = 0;
        }
    } else {
        offboard_disarmed_ticks_ = 0;
    }
    if (get_arming_state() != ArmingState::DISARMED || get_nav_state() != NavState::OFFBOARD ||
        offboard_control_->is_active()) {
        offboard_idle_ticks_ = 0;
        return;
    }
    // Require two consecutive ticks so we never race a set_offboard in progress
    if (++offboard_idle_ticks_ < 2 || !drone_agent_->is_service_ready()) {
        return;
    }
    offboard_idle_ticks_ = 0;
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Disarmed in OFFBOARD with no setpoint stream; switching to Hold.", name_.c_str());
    // DO_SET_MODE: param1=custom mode enabled, param2=AUTO main mode, param3=LOITER sub mode
    drone_agent_->sendVehicleCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f,
        static_cast<float>(static_cast<uint8_t>(Px4CustomMode::AUTO)),
        [this](uint8_t result) {
            if (result != 0) {
                RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Post-flight switch to Hold rejected (Result: %d)", name_.c_str(), result);
            }
        }, NAN, 3.0f);
}

DroneController::~DroneController()
{
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Destructor called", name_.c_str());
    if (post_flight_timer_) post_flight_timer_->cancel();
    if (offboard_guard_timer_) offboard_guard_timer_->cancel();
    if (capabilities_timer_) capabilities_timer_->cancel();
    if (traffic_episode_timer_) traffic_episode_timer_->cancel();
    if (onboard_watch_timer_) onboard_watch_timer_->cancel();
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        for (auto& t : oneshot_timers_) {
            if (t) t->cancel();
        }
        oneshot_timers_.clear();
    }
}

/**
 * @brief Sets the target position and yaw for the drone
 *
 * Updates the internal target position and yaw values.
 * These values will be used in the next trajectory setpoint message.
 *
 * @param x Target x position in meters
 * @param y Target y position in meters
 * @param z Target z position in meters (negative is up in NED frame)
 * @param yaw Target yaw angle in radians
 */
void DroneController::set_position(float x, float y, float z, float yaw) {
    // Delegate to OffboardControl to set target and manage publishing mode
    offboard_control_->set_target_position(x, y, z, yaw);
}

// Added getter implementation
NavState DroneController::get_nav_state() const {
    // Delegate to DroneState
    if (!drone_state_) {
        // Should not happen if constructed properly
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] DroneState not initialized!", name_.c_str());
        return NavState::UNKNOWN;
    }
    return drone_state_->get_nav_state();
}

// Added getter implementation for ArmingState
ArmingState DroneController::get_arming_state() const {
    // Delegate to DroneState
    if (!drone_state_) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] DroneState not initialized!", name_.c_str());
        return ArmingState::UNKNOWN;
    }
    return drone_state_->get_arming_state();
}

/**
 * @brief Initiates the takeoff sequence using offboard position control
 *
 * Enters offboard mode and commands a position 10m above the current location.
 * Uses local NED coordinates (z negative = up) which avoids AMSL altitude issues.
 */
void DroneController::takeoff() {
    constexpr float default_takeoff_height = 10.0f;  // meters above current position

    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Initiating takeoff sequence (target: %.0fm above current)...", name_.c_str(), default_takeoff_height);

    // Get current position from drone state
    float cx, cy, cz;
    if (!drone_state_->get_latest_local_position(cx, cy, cz)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Takeoff failed: no valid local position.", name_.c_str());
        return;
    }
    float cyaw = drone_state_->get_latest_local_yaw();
    float target_z = cz - default_takeoff_height;  // NED: more negative = higher

    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Current Z=%.1f, Target Z=%.1f (%.0fm up)",
        name_.c_str(), cz, target_z, default_takeoff_height);

    // Set target position — offboard control must already be running (call set_offboard first)
    offboard_control_->set_target_position(cx, cy, target_z, cyaw);

    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Takeoff target set: hold X=%.1f Y=%.1f, climb to Z=%.1f",
        name_.c_str(), cx, cy, target_z);
}

// --- Service Callback Implementations (Added) ---

void DroneController::takeoff_callback(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Takeoff service called", name_.c_str());

    const std::string locked = traffic_lockout_reason("takeoff");
    if (!locked.empty()) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), locked.c_str());
        response->success = false;
        response->message = locked;
        return;
    }

    // Drone must be armed and in offboard mode
    if (get_arming_state() != ArmingState::ARMED) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Takeoff rejected: Drone must be ARMED first.", name_.c_str());
        response->success = false;
        response->message = "Takeoff rejected: Drone must be ARMED first. Call set_offboard then arm first.";
        return;
    }
    if (get_nav_state() != NavState::OFFBOARD) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Takeoff rejected: Must be in OFFBOARD mode.", name_.c_str());
        response->success = false;
        response->message = "Takeoff rejected: Must be in OFFBOARD mode. Call set_offboard first.";
        return;
    }

    try {
        this->takeoff();
        response->success = true;
        response->message = "Takeoff command initiated (offboard climb, default 10m)";
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Takeoff command processed successfully.", name_.c_str());

    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during takeoff command: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during takeoff: ") + e.what();
    }
}

// --- Added SetPosition Callback Implementation ---
void DroneController::set_position_callback(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<drone_interfaces::srv::SetPosition::Request> request,
    std::shared_ptr<drone_interfaces::srv::SetPosition::Response> response)
{
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Set Position service called: X=%.2f, Y=%.2f, Z=%.2f, Yaw=%.2f",
                name_.c_str(), request->x, request->y, request->z, request->yaw);

    const std::string locked = traffic_lockout_reason("set_position");
    if (!locked.empty()) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), locked.c_str());
        response->success = false;
        response->message = locked;
        return;
    }

    // Basic check: Is the drone in offboard mode?
    // You might want more sophisticated checks (e.g., is it armed? is it stable?)
    // Also accept while our offboard stream is running: set_offboard returns before PX4 reports
    // the OFFBOARD switch, and this only updates the target the stream publishes.
    if (get_nav_state() != NavState::OFFBOARD && !offboard_control_->is_active()) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Set Position rejected: Drone is not in OFFBOARD mode.", name_.c_str());
        response->success = false;
        response->message = "Set Position rejected: Drone must be in OFFBOARD mode.";
        return;
    }

    try {
        // Call the internal method to update the target in OffboardControl
        this->set_position(request->x, request->y, request->z, request->yaw);
        response->success = true;
        response->message = "Set Position target updated";
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during set_position command: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during set_position: ") + e.what();
    }
}

// --- Added GetState Callback Implementation ---
void DroneController::get_state_callback(
    const std::shared_ptr<rmw_request_id_t> /*request_header*/,
    const std::shared_ptr<drone_interfaces::srv::GetState::Request> /*request*/,
    std::shared_ptr<drone_interfaces::srv::GetState::Response> response)
{
    RCLCPP_DEBUG(node_->get_logger(), "[%s][Controller] Get State service called", name_.c_str());

    try {
        // Get position data
        float local_x, local_y, local_z;
        bool position_valid = drone_state_->get_latest_local_position(local_x, local_y, local_z);

        response->local_x = local_x;
        response->local_y = local_y;
        response->local_z = local_z;
        response->position_valid = position_valid;

        // Get yaw & compass heading
        float local_yaw = drone_state_->get_latest_local_yaw();
        response->local_yaw = std::isnan(local_yaw) ? 0.0f : local_yaw;
        float compass_hdg = drone_state_->get_latest_compass_heading();
        response->compass_heading_valid = std::isfinite(compass_hdg);
        response->compass_heading = std::isfinite(compass_hdg) ? compass_hdg : 0.0f;

        // Get velocity data
        float velocity_x, velocity_y, velocity_z;
        bool velocity_valid = drone_state_->get_latest_local_velocity(velocity_x, velocity_y, velocity_z);

        response->velocity_x = velocity_x;
        response->velocity_y = velocity_y;
        response->velocity_z = velocity_z;
        response->velocity_valid = velocity_valid;

        // Get state information
        response->nav_state = drone_state_->get_raw_nav_state() == 255 ? nav_state_enum_to_string(drone_state_->get_nav_state())
                                                                       : drone_state_->nav_state_name(drone_state_->get_raw_nav_state());
        response->arming_state = arming_state_enum_to_string(drone_state_->get_arming_state());
        response->landing_state = landing_state_enum_to_string(drone_state_->get_landing_state());
        response->landed_state_valid = response->landing_state != "UNKNOWN";
        response->landed_source = drone_state_->landed_source();
        response->disarmed_in_air = drone_state_->disarmed_in_air();
        response->last_disarm_reason = drone_state_->last_disarm_reason();

        // Get global position data
        double latitude, longitude;
        float altitude;
        bool global_position_valid = drone_state_->get_latest_global_position(latitude, longitude, altitude);

        response->latitude = latitude;
        response->longitude = longitude;
        response->altitude = altitude;
        response->altitude_ellipsoid = global_position_valid ? drone_state_->get_latest_altitude_ellipsoid() : NAN;
        response->global_position_valid = global_position_valid;
        response->traffic_state = drone_state_->get_traffic_state();

        // Get battery data
        DroneState::BatteryData battery_data;
        bool battery_valid = drone_state_->get_battery_data(battery_data);
        response->battery_voltage = battery_data.voltage;
        response->battery_current = battery_data.current;
        response->battery_remaining = battery_data.remaining;
        response->battery_time_remaining = battery_data.time_remaining;
        response->battery_temperature = battery_data.temperature;
        response->battery_warning = battery_data.warning;
        response->battery_valid = battery_valid;

        // Get GPS data
        DroneState::GpsData gps_data;
        bool gps_valid = drone_state_->get_gps_data(gps_data);
        response->gps_fix_type = gps_data.fix_type;
        response->gps_satellites_used = gps_data.satellites_used;
        response->gps_hdop = gps_data.hdop;
        response->gps_vdop = gps_data.vdop;
        response->gps_accuracy_horizontal = gps_data.accuracy_horizontal;
        response->gps_accuracy_vertical = gps_data.accuracy_vertical;
        response->gps_jamming_detected = gps_data.jamming_detected;
        response->gps_spoofing_detected = gps_data.spoofing_detected;

        // Get failsafe/health data
        DroneState::FailsafeData failsafe_data;
        bool failsafe_valid = drone_state_->get_failsafe_data(failsafe_data);
        response->system_health_score = failsafe_data.system_health_score;
        response->active_warnings = failsafe_data.active_warnings;
        response->critical_failures = failsafe_data.critical_failures;
        // PX4-native health (vehicle_status / failsafe_flags)
        const DroneState::HealthData health = drone_state_->get_health();
        response->can_arm = health.status_valid && health.pre_flight_checks_pass;  // VehicleStatus.msg:138
        response->failsafe = health.failsafe;
        response->failsafe_reasons = health.failsafe_reasons;
        response->nav_state_user_intention = health.nav_state_user_intention;
        response->battery_low_remaining_time = health.battery_low_remaining_time;
        response->home_position_valid = health.flags_valid && !health.home_position_invalid;
        const DroneState::HomeData home = drone_state_->get_home();
        response->home_valid = home.valid;
        response->home_lat = home.lat;
        response->home_lon = home.lon;
        response->home_alt_amsl = home.alt_amsl;
        response->home_x = home.x;
        response->home_y = home.y;
        response->home_z = home.z;
        response->home_update_count = home.update_count;
        response->height_above_home = drone_state_->height_above_home(home);
        const DroneState::AttitudeHealth ah = drone_state_->get_attitude_health();
        response->roll_deg = ah.roll_deg;
        response->pitch_deg = ah.pitch_deg;
        response->position_trusted = ah.position_trusted;
        response->estimator_warnings = ah.estimator_warnings;
        const DroneState::TargetData tg = drone_state_->get_target();
        response->target_valid = tg.target_valid;
        response->target_lat = tg.target_lat;
        response->target_lon = tg.target_lon;
        response->target_alt = tg.target_alt;
        response->target_type = tg.target_type;
        response->target_loiter_radius = tg.target_loiter_radius;
        response->next_valid = tg.next_valid;
        response->next_lat = tg.next_lat;
        response->next_lon = tg.next_lon;
        response->manual_control_lost = failsafe_data.manual_control_lost;
        response->gcs_connection_lost = failsafe_data.gcs_connection_lost;
        response->geofence_breached = failsafe_data.geofence_breached;

        // rc_signal_*, telemetry_link_quality, packet_loss_rate, wind_*: not used by drone_core; left 0 (deprecated)

        // Get flight performance data
        response->altitude_rate = velocity_z; // Use velocity_z as altitude rate

        // Get safety status
        response->geofence_status = failsafe_data.geofence_breached ? "OUTSIDE" : "INSIDE";
        response->flight_time_elapsed = drone_state_->get_flight_time_elapsed();
        response->flight_time_limit = drone_state_->get_flight_time_limit();

        // Set success
        response->success = true;
        response->message = "State data retrieved successfully";

        RCLCPP_DEBUG(node_->get_logger(),
                    "[%s][Controller] State: Pos(%.2f,%.2f,%.2f) Valid:%d, Armed:%s, Mode:%s",
                    name_.c_str(), local_x, local_y, local_z, position_valid,
                    response->arming_state.c_str(), response->nav_state.c_str());

    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during get_state: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during get_state: ") + e.what();
    }
}

// Mission service callbacks
void DroneController::upload_mission_callback(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                                              const std::shared_ptr<drone_interfaces::srv::UploadMission::Request> request,
                                              std::shared_ptr<drone_interfaces::srv::UploadMission::Response> response)
{
    try {
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Upload mission request: %zu waypoints",
                    name_.c_str(), request->waypoints.size());

        const std::string busy = busy_reason("upload_mission");
        if (!busy.empty()) {
            response->success = false;
            response->mission_id = mission_manager_->get_mission_status().mission_id;
            response->cruise_speed_used = mission_manager_->get_cruise_speed();
            response->message = busy;
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), busy.c_str());
            return;
        }
        uint32_t mission_id = 0;
        std::string why;
        bool success = mission_manager_->upload_mission(request->waypoints, mission_id, request->cruise_speed, why);

        response->success = success;
        response->mission_id = mission_id;
        response->cruise_speed_used = mission_manager_->get_cruise_speed();
        response->message = success ? "Mission uploaded successfully" : why;

        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Mission upload %s (ID: %u)%s%s",
                    name_.c_str(), success ? "succeeded" : "refused", mission_id,
                    success ? "" : ": ", success ? "" : why.c_str());

    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during upload_mission: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during upload_mission: ") + e.what();
        response->mission_id = mission_manager_->get_mission_status().mission_id;
        response->cruise_speed_used = mission_manager_->get_cruise_speed();
    }
}

void DroneController::mission_control_callback(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                                               const std::shared_ptr<drone_interfaces::srv::MissionControl::Request> request,
                                               std::shared_ptr<drone_interfaces::srv::MissionControl::Response> response)
{
    try {
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Mission control command: %s",
                    name_.c_str(), request->command.c_str());

        bool success = false;
        std::string message;

        const std::string locked = (request->command == "START" || request->command == "RESUME")
            ? traffic_lockout_reason(request->command)
            : std::string();
        const std::string busy = request->command == "START" ? busy_reason("START") : std::string();
        if (!locked.empty()) {
            success = false;
            message = locked;
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), locked.c_str());
        } else if (!busy.empty()) {
            success = false;
            message = busy;
            RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), busy.c_str());
        } else if (request->command == "START" || request->command == "RESUME") {
            const bool is_start = request->command == "START";
            uint8_t patrol_id = 0;
            if (patrol_available(patrol_id)) {
                // fly the mission in the PX4 external mode PATROL (from the air or from the ground)
                success = patrol_start(is_start, message);
            } else {
                success = false;
                message = std::string(is_start ? "START" : "RESUME") +
                          " refused: PATROL mode is not available on " + name_ +
                          " (drone_patrol not running or not registered with PX4)";
                RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), message.c_str());
            }
        } else if (request->command == "PAUSE" || request->command == "STOP") {
            const bool pause = request->command == "PAUSE";
            success = pause ? mission_manager_->pause_mission() : mission_manager_->stop_mission();
            if (drone_state_->get_patrol_nav_state() != 0 &&
                drone_state_->get_raw_nav_state() == drone_state_->get_patrol_nav_state()) {
                send_hold(pause ? "mission PAUSE" : "mission STOP");
                success = true;
                message = pause ? "Mission paused (PX4 Hold)" : "Mission stopped (PX4 Hold)";
            } else {
                message = success ? (pause ? "Mission paused" : "Mission stopped")
                                  : (pause ? "Failed to pause mission" : "Failed to stop mission");
            }
        } else if (request->command == "CLEAR") {
            success = mission_manager_->clear_mission();
            message = success ? "Mission cleared" : "Failed to clear mission";
        } else if (request->command == "GOTO_ITEM") {
            success = false;
            message = "GOTO_ITEM is not supported: missions run from START/RESUME in PATROL";
        } else {
            message = "Unknown mission command: " + request->command;
        }

        // Get current mission status
        auto status = mission_manager_->get_mission_status();

        response->success = success;
        response->message = message;
        response->current_item = status.current_item;
        response->total_items = status.total_items;

        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Mission control result: %s",
                    name_.c_str(), message.c_str());

    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during mission_control: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during mission_control: ") + e.what();
        response->current_item = 0;
        response->total_items = 0;
    }
}

void DroneController::get_mission_status_callback(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                                                 const std::shared_ptr<drone_interfaces::srv::GetMissionStatus::Request> /*request*/,
                                                 std::shared_ptr<drone_interfaces::srv::GetMissionStatus::Response> response)
{
    try {
        auto status = mission_manager_->get_mission_status();

        response->success = true;
        response->message = "Mission status retrieved successfully";
        response->mission_valid = status.mission_valid;
        response->mission_finished = status.mission_finished;
        response->mission_running = status.mission_running;
        response->current_item = status.current_item;
        response->total_items = status.total_items;
        response->mission_id = status.mission_id;
        response->mission_progress = status.mission_progress;
        response->mission_failed = status.mission_failed;
        response->failure_reason = status.failure_reason;
        response->mission_paused = status.mission_paused;

        RCLCPP_DEBUG(node_->get_logger(), "[%s][Controller] Mission status: Valid:%d Running:%d Progress:%.1f%% (%u/%u)",
                     name_.c_str(), status.mission_valid, status.mission_running,
                     status.mission_progress * 100.0f, status.current_item, status.total_items);

    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Exception during get_mission_status: %s", name_.c_str(), e.what());
        response->success = false;
        response->message = std::string("Exception during get_mission_status: ") + e.what();
        response->mission_valid = false;
        response->mission_finished = false;
        response->mission_running = false;
        response->current_item = 0;
        response->total_items = 0;
        response->mission_id = 0;
        response->mission_progress = 0.0f;
    }
}

// =====================================================================================================================
// PATROL external mode link (drone_patrol, px4-ros2-interface-lib release/1.18)
// =====================================================================================================================
void DroneController::setup_patrol_link() {
    patrol_plan_pub_ = node_->create_publisher<drone_interfaces::msg::PatrolPlan>(
        "/" + name_ + "/patrol/plan", rclcpp::QoS(1).reliable().transient_local());
    patrol_status_sub_ = node_->create_subscription<drone_interfaces::msg::PatrolStatus>(
        "/" + name_ + "/patrol/status", rclcpp::QoS(10).reliable(),
        [this](const drone_interfaces::msg::PatrolStatus::SharedPtr msg) {
            bool was_registered = false;
            {
                std::lock_guard<std::mutex> lock(patrol_mutex_);
                was_registered = patrol_status_.registered;
                patrol_status_ = *msg;
                patrol_rx_ = std::chrono::steady_clock::now();
            }
            if (msg->registered && !was_registered) {
                RCLCPP_INFO(node_->get_logger(), "[%s][Controller] PATROL registered with PX4 as nav_state %u",
                            name_.c_str(), msg->nav_state);
            }
            if (msg->registered) {
                drone_state_->set_patrol_nav_state(msg->nav_state);
            }
            mission_manager_->apply_patrol_status(*msg);
        });
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] PATROL link: %s / %s", name_.c_str(),
                patrol_plan_pub_->get_topic_name(), patrol_status_sub_->get_topic_name());

    // drone_landing's heartbeat: only its arrival time matters here (the fleet API reads the content).
    lz_status_sub_ = node_->create_subscription<drone_interfaces::msg::LzStatus>(
        "/" + name_ + "/lz_status", rclcpp::QoS(10).reliable(),
        [this](const drone_interfaces::msg::LzStatus::SharedPtr) {
            std::lock_guard<std::mutex> lock(patrol_mutex_);
            lz_rx_ = std::chrono::steady_clock::now();
        });
    onboard_watch_since_ = std::chrono::steady_clock::now();
    onboard_watch_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this]() { onboard_node_watch(); });
}

double DroneController::patrol_age_s() const {
    std::lock_guard<std::mutex> lock(patrol_mutex_);
    const auto since = patrol_rx_ == std::chrono::steady_clock::time_point{} ? onboard_watch_since_ : patrol_rx_;
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}

bool DroneController::landing_fresh(bool* seen) const {
    std::lock_guard<std::mutex> lock(patrol_mutex_);
    const bool rx = lz_rx_ != std::chrono::steady_clock::time_point{};
    if (seen) {
        *seen = rx;
    }
    return rx && std::chrono::duration<double>(std::chrono::steady_clock::now() - lz_rx_).count() <
                     PATROL_HEARTBEAT_TIMEOUT_S;
}

double DroneController::landing_age_s() const {
    std::lock_guard<std::mutex> lock(patrol_mutex_);
    const auto since = lz_rx_ == std::chrono::steady_clock::time_point{} ? onboard_watch_since_ : lz_rx_;
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}

// 10 Hz. A node that died in flight takes its PX4 registrations with it and can't say so itself: tell the pilot
// (CRITICAL log, and the capabilities the fleet API turns into its onboard_check_lost alert) as soon as it is
// ONBOARD_NODE_STALE_S quiet. drone_patrol in BVLOS mode is also surveillance loss (traffic_periodic_check).
void DroneController::onboard_node_watch() {
    const bool armed = get_arming_state() == ArmingState::ARMED;
    auto lost = drone_core::safety::onboard_nodes_lost(armed, patrol_age_s(), landing_age_s());
    std::vector<std::string> gone, back;
    {
        std::lock_guard<std::mutex> lock(patrol_mutex_);
        auto has = [](const std::vector<std::pair<std::string, std::string>>& v, const std::string& node) {
            return std::any_of(v.begin(), v.end(), [&](const auto& x) { return x.first == node; });
        };
        for (const auto& l : lost) {
            if (!has(onboard_nodes_lost_, l.first)) gone.push_back(l.second);
        }
        for (const auto& l : onboard_nodes_lost_) {
            if (!has(lost, l.first)) back.push_back(l.first);
        }
        // Keep the age from the moment it was declared lost: the capabilities change only on an edge.
        std::vector<std::pair<std::string, std::string>> keep;
        for (const auto& l : lost) {
            auto it = std::find_if(onboard_nodes_lost_.begin(), onboard_nodes_lost_.end(),
                                   [&](const auto& x) { return x.first == l.first; });
            keep.push_back(it == onboard_nodes_lost_.end() ? l : *it);
        }
        onboard_nodes_lost_ = keep;
    }
    for (const auto& p : gone) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] CRITICAL: %s", name_.c_str(), p.c_str());
    }
    for (const auto& n : back) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s %s", name_.c_str(), n.c_str(),
                    armed ? "reporting again" : "no longer watched (disarmed)");
    }
    // The capabilities carry both nodes' freshness: send a change now rather than at the next 1 s check, so the
    // pre-flight check names a stalled node as soon as drone_core judges it.
    // Compared with what was last published, not last seen here: the 1 s check can publish a stall between two of
    // these ticks, and the recovery must then go out at the next tick too.
    const bool fresh_edge = patrol_fresh() != patrol_fresh_last_ || landing_fresh() != landing_fresh_last_;
    if (!gone.empty() || !back.empty() || fresh_edge) {
        publish_capabilities(true);
    }
}

// =====================================================================================================================
// one job per drone (onboard check) + capabilities topic
// =====================================================================================================================
std::string DroneController::busy_reason(const char* what) const {
    const auto s = mission_manager_->get_mission_status();
    if (!s.mission_running && !s.mission_paused) {
        return "";
    }
    char buf[240];
    std::snprintf(buf, sizeof(buf),
                  "%s refused: mission %u is %s (item %u of %u). One job per drone: STOP it first%s.",
                  what, s.mission_id, s.mission_running ? "running" : "paused", s.current_item, s.total_items,
                  s.mission_paused ? ", or RESUME it" : "");
    return buf;
}

std::string DroneController::airborne_problem(const std::string& what) const {
    const ArmingState arming = get_arming_state();
    if (arming != ArmingState::ARMED) {
        return what + " requires an armed, airborne vehicle (vehicle is " + arming_state_enum_to_string(arming) + ")";
    }
    switch (drone_state_->get_landing_state()) {
        case LandingState::AIRBORNE:
            return "";
        case LandingState::LANDED:
            return what + " refused: vehicle has landed (PX4 land detector); waiting for PX4 auto-disarm";
        case LandingState::ON_GROUND:
            return what + " refused: vehicle is armed on the ground and has not taken off";
        default:
            return what + " refused: " + drone_state_->landed_state_problem();
    }
}

std::string DroneController::takeoff_problem(const std::string& what) const {
    const ArmingState arming = get_arming_state();
    if (arming == ArmingState::ARMED) {
        return what + " refused: vehicle is armed (" + landing_state_enum_to_string(drone_state_->get_landing_state()) +
               "); " + what + " starts from a disarmed, landed vehicle";
    }
    if (arming != ArmingState::DISARMED || drone_state_->get_landing_state() != LandingState::LANDED) {
        const std::string why = drone_state_->landed_state_problem();
        return what + " requires a disarmed, landed vehicle" + (why.empty() ? std::string() : " (" + why + ")");
    }
    return "";
}

namespace {
using drone_core::safety::json_escape;
using drone_core::safety::trim_ws;

double system_wall_seconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}  // namespace

void DroneController::log_companion_reject_throttled(
    const std::string& reason,
    std::chrono::steady_clock::time_point now_steady) {
    bool should_log = false;
    {
        std::lock_guard<std::mutex> lock(companion_mutex_);
        if (last_companion_reject_log_ == std::chrono::steady_clock::time_point{} ||
            now_steady - last_companion_reject_log_ >= drone_core::safety::kRejectLogThrottle) {
            last_companion_reject_log_ = now_steady;
            should_log = true;
        }
    }
    if (should_log) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Rejected companion status update: %s",
                    name_.c_str(), reason.c_str());
    }
}

void DroneController::apply_companion_json(const std::string& raw_in, bool from_file, double wall_now_s) {
    const auto now_steady = std::chrono::steady_clock::now();
    const double eff_wall = (wall_now_s > 0.0) ? wall_now_s : system_wall_seconds();
    CompanionStatus prev;
    {
        std::lock_guard<std::mutex> lock(companion_mutex_);
        prev = companion_status_;
    }
    CompanionStatus next;
    std::string reject_reason;
    const auto status = drone_core::safety::parse_companion_json(
        raw_in, prev, from_file, eff_wall, now_steady, next, reject_reason);
    if (status == drone_core::safety::CompanionParseStatus::REJECTED) {
        log_companion_reject_throttled(reject_reason, now_steady);
        return;
    }
    if (status == drone_core::safety::CompanionParseStatus::IGNORED_STALE_FILE) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(companion_mutex_);
        companion_status_ = std::move(next);
    }
}

void DroneController::setup_traffic_override() {
    auto declare_if_needed = [this](const std::string& key, const rclcpp::ParameterValue& def) {
        if (!node_->has_parameter(key)) {
            node_->declare_parameter(key, def);
        }
    };
    declare_if_needed("traffic.clear_s", rclcpp::ParameterValue(20.0));
    declare_if_needed("traffic.status_stale_s", rclcpp::ParameterValue(1.5));
    declare_if_needed("traffic.lost_grace_s", rclcpp::ParameterValue(10.0));
    declare_if_needed("traffic.recovery", rclcpp::ParameterValue(std::string("rtl")));
    declare_if_needed("traffic.bvlos_mode", rclcpp::ParameterValue(false));

    traffic_avoidance_pub_ = node_->create_publisher<drone_interfaces::msg::TrafficAvoidance>(
        "/" + name_ + "/traffic/avoidance", rclcpp::QoS(10).reliable());
    traffic_status_sub_ = node_->create_subscription<drone_interfaces::msg::TrafficStatus>(
        "/" + name_ + "/traffic/status", rclcpp::QoS(1).reliable(),
        [this](const drone_interfaces::msg::TrafficStatus::SharedPtr msg) { on_traffic_status(*msg); });
    geofence_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/" + name_ + "/geofence_status", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg) { on_geofence_status_json(msg->data); });
    bvlos_mode_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/" + name_ + "/bvlos_mode", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            bvlos_mode_topic_ = msg->data;
        });
    traffic_override_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "/" + name_ + "/traffic_override",
        [this](const std::shared_ptr<rmw_request_id_t> /*header*/,
               const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            uint32_t cleared_icao = 0;
            size_t suppressed = 0;
            {
                std::lock_guard<std::mutex> lock(traffic_mutex_);
                cleared_icao = traffic_episode_icao_;
                for (uint32_t ic : traffic_latest_warning_icaos_) {
                    traffic_overridden_icaos_.insert(ic);
                }
                if (cleared_icao != 0) {
                    traffic_overridden_icaos_.insert(cleared_icao);
                }
                suppressed = traffic_overridden_icaos_.size();
                ++traffic_episode_gen_;
                traffic_episode_active_ = false;
                traffic_episode_recovering_ = false;
                traffic_manoeuvre_accepted_ = false;
                traffic_command_in_progress_ = false;
                traffic_episode_action_ = drone_interfaces::msg::TrafficAvoidance::ACTION_NONE;
                traffic_episode_icao_ = 0;
                traffic_episode_callsign_.clear();
                traffic_starter_clear_ok_ = false;
            }
            drone_state_->set_traffic_state("");
            RCLCPP_WARN(node_->get_logger(),
                        "[%s][Controller] Operator traffic_override applied (%zu warning track(s) suppressed)",
                        name_.c_str(), suppressed);
            res->success = true;
            res->message = cleared_icao != 0
                ? ("Traffic avoidance override applied (" + drone_core::safety::format_icao_hex(cleared_icao) + ")")
                : "Traffic avoidance override applied (no active episode)";
        });
    traffic_episode_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100),
                                                      [this]() { traffic_periodic_check(); });
}

std::string DroneController::traffic_lockout_reason(const std::string& what) const {
    std::lock_guard<std::mutex> lock(traffic_mutex_);
    if (!traffic_episode_active_) {
        return "";
    }
    return what + " refused: traffic avoidance active (" +
           drone_core::safety::format_icao_hex(traffic_episode_icao_) + ")";
}

std::string DroneController::landed_state_unknown(LandingState landing) const {
    if (landing != LandingState::UNKNOWN) {
        return "";
    }
    const std::string why = drone_state_->landed_state_problem();
    return why.empty() ? std::string("PX4 landed state unknown") : why;
}

std::string DroneController::episode_end_on_ground(bool armed, LandingState landing) {
    return armed ? "landed: PX4 land detector " + landing_state_enum_to_string(landing) : std::string("disarmed");
}

void DroneController::clear_traffic_episode(const char* why) {
    bool was_active = false;
    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        was_active = traffic_episode_active_;
        ++traffic_episode_gen_;
        traffic_episode_active_ = false;
        traffic_episode_recovering_ = false;
        traffic_manoeuvre_accepted_ = false;
        traffic_command_in_progress_ = false;
        traffic_episode_action_ = drone_interfaces::msg::TrafficAvoidance::ACTION_NONE;
        traffic_episode_icao_ = 0;
        traffic_episode_callsign_.clear();
        traffic_starter_clear_ok_ = false;
    }
    drone_state_->set_traffic_state("");
    if (was_active) {
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] Traffic episode ended (%s).", name_.c_str(), why);
    }
}

void DroneController::on_geofence_status_json(const std::string& raw) {
    bool known = false;
    float floor_m = NAN;
    std::string err;
    if (!drone_core::safety::parse_geofence_floor_json(raw, known, floor_m, &err)) {
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] Rejected geofence_status floor update: %s",
                    name_.c_str(), err.c_str());
        return;
    }
    std::lock_guard<std::mutex> lock(traffic_mutex_);
    geofence_floor_known_ = known;
    geofence_floor_m_ = floor_m;
}

void DroneController::publish_traffic_avoidance(
    uint8_t phase,
    uint8_t action,
    uint8_t result,
    float target_alt_amsl_m,
    const std::string& reason,
    const TrafficCommandContext& ctx) {
    drone_interfaces::msg::TrafficAvoidance m;
    m.header.stamp = node_->get_clock()->now();
    m.icao_address = ctx.icao_address;
    m.callsign = ctx.callsign;
    m.phase = phase;
    m.action = action;
    m.result = result;
    m.reason = reason;
    m.prev_nav_state = ctx.prev_nav_state;
    m.target_alt_amsl_m = target_alt_amsl_m;
    m.range_m = ctx.range_m;
    m.rel_alt_m = ctx.rel_alt_m;
    m.alt_datum = ctx.alt_datum;
    traffic_avoidance_pub_->publish(m);
}

void DroneController::fail_or_escalate_traffic_manoeuvre(
    uint64_t gen,
    uint8_t phase,
    uint8_t action,
    float report_target,
    const TrafficCommandContext& ctx,
    const std::string& reason,
    uint8_t fail_res,
    const std::string& fail_desc) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        if (gen != traffic_episode_gen_) return;
    }

    const std::string step_reason = reason.empty() ? fail_desc : (reason + ": " + fail_desc);
    publish_traffic_avoidance(phase, action, fail_res, report_target, step_reason, ctx);

    if (phase == TA::PHASE_CLEARED) {
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            if (gen == traffic_episode_gen_) {
                traffic_command_in_progress_ = false;
                traffic_episode_active_ = false;
                traffic_episode_recovering_ = false;
                traffic_manoeuvre_accepted_ = false;
                traffic_episode_action_ = TA::ACTION_NONE;
                traffic_episode_icao_ = 0;
                traffic_episode_callsign_.clear();
            }
        }
        drone_state_->set_traffic_state("");
        RCLCPP_WARN(node_->get_logger(),
                    "[%s][Controller] Traffic recovery %s not accepted: %s",
                    name_.c_str(), drone_core::safety::traffic_action_name(action), fail_desc.c_str());
        return;
    }

    const uint8_t next_act = drone_core::safety::next_traffic_escalation_action(action);
    if (next_act != TA::ACTION_NONE) {
        const std::string esc_reason = std::string(drone_core::safety::traffic_action_name(action)) +
                                       " failed (" + fail_desc + "); escalating to " +
                                       drone_core::safety::traffic_action_name(next_act);
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] TRAFFIC AVOIDANCE: %s",
                    name_.c_str(), esc_reason.c_str());
        send_traffic_manoeuvre(gen, TA::PHASE_ESCALATED, next_act, NAN, ctx, esc_reason);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        if (gen == traffic_episode_gen_) {
            traffic_command_in_progress_ = false;
            traffic_episode_active_ = false;
            traffic_episode_recovering_ = false;
            traffic_manoeuvre_accepted_ = false;
            traffic_episode_action_ = TA::ACTION_NONE;
        }
    }
    drone_state_->set_traffic_state("ALERT");
    RCLCPP_ERROR(node_->get_logger(),
                 "[%s][Controller] TRAFFIC AVOIDANCE FAILED for %s in %s: %s",
                 name_.c_str(), drone_core::safety::format_icao_hex(ctx.icao_address).c_str(),
                 ctx.prev_nav_state.c_str(), fail_desc.c_str());
}

void DroneController::send_traffic_manoeuvre(
    uint64_t gen,
    uint8_t phase,
    uint8_t action,
    float target_alt_amsl_m,
    const TrafficCommandContext& ctx,
    const std::string& reason) {
    using TA = drone_interfaces::msg::TrafficAvoidance;

    if (!drone_agent_->is_service_ready()) {
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            if (gen != traffic_episode_gen_) return;
            traffic_command_in_progress_ = false;
            traffic_episode_active_ = false;
            traffic_episode_recovering_ = false;
            traffic_manoeuvre_accepted_ = false;
        }
        drone_state_->set_traffic_state("ALERT");
        const std::string why = "PX4 command service not ready";
        RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] TRAFFIC AVOIDANCE FAILED for %s: %s",
                     name_.c_str(), drone_core::safety::format_icao_hex(ctx.icao_address).c_str(), why.c_str());
        publish_traffic_avoidance(phase, TA::ACTION_NONE, TA::RESULT_NOT_SENT, NAN, why, ctx);
        return;
    }

    // PX4 v1.18 rejects VEHICLE_CMD_DO_CHANGE_ALTITUDE unless nav_state is already AUTO_LOITER or GUIDED_COURSE
    // (Commander.cpp:909-922, navigator_main.cpp:439-445). Switch to Hold first (Loiter::on_activation brakes at the
    // preprojected stop point rather than keeping a mission/RTL waypoint, loiter.cpp:54-66, :131-132), wait until
    // vehicle_status shows AUTO_LOITER, and then send VEHICLE_CMD_DO_CHANGE_ALTITUDE.
    if (action == TA::ACTION_DESCEND_HOLD &&
        drone_state_->get_raw_nav_state() != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER) {
        drone_agent_->sendCommand(
            VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 4.0f, 3.0f, NAN, NAN, NAN, NAN,
            [this, gen, phase, action, target_alt_amsl_m, ctx, reason](const DroneAgent::Ack& hold_ack) {
                using TA = drone_interfaces::msg::TrafficAvoidance;
                {
                    std::lock_guard<std::mutex> lock(traffic_mutex_);
                    if (gen != traffic_episode_gen_) return;
                }
                if (!hold_ack.accepted()) {
                    const uint8_t fail_res = hold_ack.replied ? TA::RESULT_REJECTED : TA::RESULT_NO_ACK;
                    fail_or_escalate_traffic_manoeuvre(
                        gen, phase, action, target_alt_amsl_m, ctx, reason, fail_res, DroneAgent::describe(hold_ack));
                    return;
                }
                if (drone_state_->get_raw_nav_state() == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER) {
                    send_traffic_manoeuvre(gen, phase, action, target_alt_amsl_m, ctx, reason);
                    return;
                }
                auto holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
                const auto start = std::chrono::steady_clock::now();
                std::lock_guard<std::mutex> lock(timers_mutex_);
                *holder = node_->create_wall_timer(
                    std::chrono::milliseconds(25),
                    [this, holder, start, gen, phase, action, target_alt_amsl_m, ctx, reason]() {
                        using TA = drone_interfaces::msg::TrafficAvoidance;
                        bool same_gen = false;
                        {
                            std::lock_guard<std::mutex> tflock(traffic_mutex_);
                            same_gen = (gen == traffic_episode_gen_);
                        }
                        const bool in_hold =
                            drone_state_->get_raw_nav_state() == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
                        const bool expired = std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(1500);
                        if (same_gen && !in_hold && !expired) return;
                        {
                            std::lock_guard<std::mutex> tlock(timers_mutex_);
                            if (!*holder) return;
                            (*holder)->cancel();
                            oneshot_timers_.erase(std::remove(oneshot_timers_.begin(), oneshot_timers_.end(), *holder),
                                                  oneshot_timers_.end());
                            holder->reset();
                        }
                        if (!same_gen) return;
                        if (!in_hold) {
                            fail_or_escalate_traffic_manoeuvre(
                                gen, phase, action, target_alt_amsl_m, ctx, reason, TA::RESULT_REJECTED,
                                "PX4 accepted Hold before altitude descent, still in " +
                                    drone_state_->nav_state_name(drone_state_->get_raw_nav_state()) + " after 1.5 s");
                            return;
                        }
                        send_traffic_manoeuvre(gen, phase, action, target_alt_amsl_m, ctx, reason);
                    });
                oneshot_timers_.push_back(*holder);
            });
        return;
    }

    uint32_t cmd = 0;
    float p1 = NAN, p2 = NAN, p3 = NAN;
    float report_target = NAN;
    switch (action) {
        case TA::ACTION_DESCEND_HOLD:
            cmd = VehicleCommand::VEHICLE_CMD_DO_CHANGE_ALTITUDE;
            p1 = target_alt_amsl_m;
            p2 = 0.0f;  // MAV_FRAME_GLOBAL (navigator_main.cpp:471)
            report_target = target_alt_amsl_m;
            break;
        case TA::ACTION_HOLD:
            cmd = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
            p1 = 1.0f;
            p2 = 4.0f;  // PX4_CUSTOM_MAIN_MODE_AUTO
            p3 = 3.0f;  // PX4_CUSTOM_SUB_MODE_AUTO_LOITER
            break;
        case TA::ACTION_LAND:
            cmd = VehicleCommand::VEHICLE_CMD_NAV_LAND;
            break;
        case TA::ACTION_RTL:
            cmd = VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH;
            break;
        default:
            return;
    }

    drone_agent_->sendCommand(
        cmd, p1, p2, p3, NAN, NAN, NAN, NAN,
        [this, gen, phase, action, report_target, ctx, reason](const DroneAgent::Ack& ack) {
            using TA = drone_interfaces::msg::TrafficAvoidance;
            {
                std::lock_guard<std::mutex> lock(traffic_mutex_);
                if (gen != traffic_episode_gen_) return;
            }
            if (ack.accepted()) {
                {
                    std::lock_guard<std::mutex> lock(traffic_mutex_);
                    if (gen != traffic_episode_gen_) return;
                    traffic_command_in_progress_ = false;
                    if (phase == TA::PHASE_CLEARED) {
                        traffic_episode_active_ = false;
                        traffic_episode_recovering_ = false;
                        traffic_manoeuvre_accepted_ = false;
                        traffic_episode_action_ = TA::ACTION_NONE;
                        traffic_episode_icao_ = 0;
                        traffic_episode_callsign_.clear();
                    } else if (ctx.from_warning) {
                        traffic_manoeuvre_accepted_ = true;
                        traffic_episode_action_ = action;
                    }
                }
                if (phase == TA::PHASE_CLEARED) {
                    drone_state_->set_traffic_state("");
                } else if (ctx.from_warning) {
                    drone_state_->set_traffic_state("AVOIDING");
                } else {
                    drone_state_->set_traffic_state("ALERT");
                }
                RCLCPP_WARN(node_->get_logger(),
                            "[%s][Controller] TRAFFIC AVOIDANCE %s accepted (%s -> %s)",
                            name_.c_str(), drone_core::safety::format_icao_hex(ctx.icao_address).c_str(),
                            ctx.prev_nav_state.c_str(), drone_core::safety::traffic_action_name(action));
                publish_traffic_avoidance(phase, action, TA::RESULT_ACCEPTED, report_target, reason, ctx);
                return;
            }

            const uint8_t fail_res = ack.replied ? TA::RESULT_REJECTED : TA::RESULT_NO_ACK;
            fail_or_escalate_traffic_manoeuvre(
                gen, phase, action, report_target, ctx, reason, fail_res, DroneAgent::describe(ack));
        });
}

void DroneController::on_traffic_status(const drone_interfaces::msg::TrafficStatus& msg) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    using TC = drone_interfaces::msg::TrafficConflict;

    const auto now = std::chrono::steady_clock::now();
    const uint8_t raw_nav = drone_state_->get_raw_nav_state();
    const bool armed = get_arming_state() == ArmingState::ARMED;
    const LandingState landing = drone_state_->get_landing_state();
    const bool airborne = armed && landing == LandingState::AIRBORNE;
    const std::string landed_unknown = landed_state_unknown(landing);
    const DroneState::HealthData health = drone_state_->get_health();
    const DroneState::HomeData home = drone_state_->get_home();
    const float h_above_home = drone_state_->height_above_home(home);
    const std::string nav_name = raw_nav == 255
        ? nav_state_enum_to_string(drone_state_->get_nav_state())
        : drone_state_->nav_state_name(raw_nav);

    bool bvlos_param = false;
    node_->get_parameter("traffic.bvlos_mode", bvlos_param);
    drone_interfaces::msg::PatrolStatus patrol;
    const bool patrol_ok = patrol_fresh(&patrol);
    const std::string daa_problem = drone_core::safety::daa_gate_problem(
        patrol_ok, patrol.daa_check_registered, patrol.registration_problem, patrol_age_s());
    double lost_grace_s = 10.0;
    node_->get_parameter("traffic.lost_grace_s", lost_grace_s);

    std::set<uint32_t> raw_warnings;
    for (const auto& c : msg.conflicts) {
        if (c.tier == TC::TIER_WARNING) {
            raw_warnings.insert(c.icao_address);
        }
    }

    bool floor_known = false;
    float floor_m = NAN;
    bool bvlos_mode = false;
    const TC* worst = nullptr;
    bool episode_was_active = false;
    uint32_t ep_icao = 0;

    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        traffic_status_received_ = true;
        traffic_last_status_ = msg;
        traffic_status_rx_ = now;
        traffic_latest_warning_icaos_ = raw_warnings;

        // Clear override entries once their track is no longer at TIER_WARNING.
        for (auto it = traffic_overridden_icaos_.begin(); it != traffic_overridden_icaos_.end();) {
            if (raw_warnings.find(*it) == raw_warnings.end()) {
                it = traffic_overridden_icaos_.erase(it);
            } else {
                ++it;
            }
        }
        // Clear alert deduplication entries for tracks that left TIER_WARNING.
        for (auto it = traffic_alerted_reasons_.begin(); it != traffic_alerted_reasons_.end();) {
            if (raw_warnings.find(it->first) == raw_warnings.end()) {
                it = traffic_alerted_reasons_.erase(it);
            } else {
                ++it;
            }
        }

        for (const auto& c : msg.conflicts) {
            if (c.tier != TC::TIER_WARNING) continue;
            if (traffic_overridden_icaos_.count(c.icao_address) > 0) continue;
            if (worst == nullptr || c.range_m < worst->range_m) {
                worst = &c;
            }
        }

        // A healthy feed ends a surveillance-loss episode, unless BVLOS mode also counts the dropped DAA arming
        // check (traffic_periodic_check): that episode must keep its start time to reach the Return.
        if (msg.surveillance_ok && !((bvlos_mode_topic_ || bvlos_param) && !daa_problem.empty())) {
            traffic_surveillance_lost_ = false;
            traffic_surveillance_alert_sent_ = false;
            traffic_surveillance_rtl_sent_ = false;
        }

        floor_known = geofence_floor_known_;
        floor_m = geofence_floor_m_;
        bvlos_mode = bvlos_mode_topic_ || bvlos_param;
        episode_was_active = traffic_episode_active_;
        ep_icao = traffic_episode_icao_;
    }

    // If an episode is active and PX4 entered a failsafe, pilot took manual control, or the drone landed, yield.
    // An unknown landed state (PX4 data stale) is not "landed": the episode stays (traffic_periodic_check).
    const bool known_not_airborne = !airborne && landed_unknown.empty();
    if (episode_was_active &&
        (known_not_airborne || drone_core::safety::is_manual_pilot_mode(raw_nav) || health.failsafe)) {
        if (health.failsafe) {
            drone_core::safety::TrafficDecisionInput fs_in;
            fs_in.armed = armed;
            fs_in.airborne = airborne;
            fs_in.raw_nav_state = raw_nav;
            fs_in.px4_failsafe = true;
            fs_in.failsafe_reasons = health.failsafe_reasons;
            fs_in.has_warning = true;
            const auto fs_dec = drone_core::safety::choose_traffic_action(fs_in);
            TrafficCommandContext ctx;
            ctx.icao_address = worst ? worst->icao_address : ep_icao;
            ctx.callsign = worst ? worst->callsign : "";
            ctx.prev_nav_state = nav_name;
            ctx.range_m = worst ? worst->range_m : NAN;
            ctx.rel_alt_m = worst ? worst->rel_alt_m : NAN;
            ctx.alt_datum = worst ? worst->alt_datum : TC::DATUM_UNKNOWN;
            clear_traffic_episode("PX4 failsafe active");
            drone_state_->set_traffic_state("ALERT");
            publish_traffic_avoidance(TA::PHASE_ALERT_ONLY, TA::ACTION_NONE, TA::RESULT_NOT_SENT,
                                      NAN, fs_dec.reason, ctx);
            return;
        }
        clear_traffic_episode(known_not_airborne ? episode_end_on_ground(armed, landing).c_str() : "manual pilot mode");
    }

    if (worst != nullptr) {
        drone_core::safety::TrafficDecisionInput in;
        in.armed = armed;
        in.airborne = airborne;
        in.landed_state_unknown = landed_unknown;
        in.raw_nav_state = raw_nav;
        in.px4_failsafe = health.failsafe;
        in.failsafe_reasons = health.failsafe_reasons;
        in.has_warning = true;
        in.alt_datum = worst->alt_datum;
        in.rel_alt_m = worst->rel_alt_m;
        in.vertical_rate_mps = worst->vertical_rate_mps;
        in.time_to_loss_of_wc_s = worst->time_to_loss_of_wc_s;
        in.home_valid = home.valid;
        in.home_alt_amsl = home.alt_amsl;
        in.height_above_home = h_above_home;
        in.floor_known = floor_known;
        in.floor_m = floor_m;
        in.bvlos_mode = bvlos_mode;
        in.lost_grace_s = lost_grace_s;

        const auto dec = drone_core::safety::choose_traffic_action(in);
        if (!dec.valid) {
            return;
        }

        TrafficCommandContext ctx;
        ctx.icao_address = worst->icao_address;
        ctx.callsign = worst->callsign;
        ctx.prev_nav_state = nav_name;
        ctx.range_m = worst->range_m;
        ctx.rel_alt_m = worst->rel_alt_m;
        ctx.alt_datum = worst->alt_datum;
        ctx.from_warning = true;

        if (dec.phase == TA::PHASE_ALERT_ONLY) {
            bool emit = false;
            {
                std::lock_guard<std::mutex> lock(traffic_mutex_);
                auto it = traffic_alerted_reasons_.find(worst->icao_address);
                if (it == traffic_alerted_reasons_.end() || it->second != dec.reason) {
                    traffic_alerted_reasons_[worst->icao_address] = dec.reason;
                    emit = true;
                }
            }
            drone_state_->set_traffic_state("ALERT");
            if (emit) {
                RCLCPP_INFO(node_->get_logger(),
                            "[%s][Controller] Traffic warning %s (%s): %s (alert only)",
                            name_.c_str(), drone_core::safety::format_icao_hex(worst->icao_address).c_str(),
                            nav_name.c_str(), dec.reason.c_str());
                publish_traffic_avoidance(TA::PHASE_ALERT_ONLY, TA::ACTION_NONE, TA::RESULT_NOT_SENT,
                                          NAN, dec.reason, ctx);
            }
            return;
        }

        // Active manoeuvre decision (PHASE_START).
        uint64_t gen = 0;
        bool should_send = false;
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            if (traffic_episode_active_) {
                traffic_episode_recovering_ = false;
                traffic_starter_clear_ok_ = false;
                if (traffic_manoeuvre_accepted_ || traffic_command_in_progress_) {
                    should_send = false;
                } else {
                    traffic_command_in_progress_ = true;
                    gen = ++traffic_episode_gen_;
                    should_send = true;
                }
            } else {
                traffic_episode_active_ = true;
                traffic_episode_recovering_ = false;
                traffic_manoeuvre_accepted_ = false;
                traffic_command_in_progress_ = true;
                traffic_episode_icao_ = worst->icao_address;
                traffic_episode_callsign_ = worst->callsign;
                traffic_starter_clear_ok_ = false;
                gen = ++traffic_episode_gen_;
                should_send = true;
            }
        }
        drone_state_->set_traffic_state("AVOIDING");
        if (!should_send) {
            return;
        }

        release_control_to_px4("traffic avoidance");
        send_traffic_manoeuvre(gen, TA::PHASE_START, dec.action, dec.target_alt_amsl_m, ctx, dec.reason);
        return;
    }

    // No non-overridden warning conflicts in this TrafficStatus message.
    if (msg.surveillance_ok) {
        bool in_episode = false;
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            if (traffic_episode_active_ && !traffic_command_in_progress_) {
                in_episode = true;
                if (!traffic_episode_recovering_) {
                    traffic_episode_recovering_ = true;
                    traffic_clear_since_ = now;
                }
                // Starter aircraft must be gone from conflicts or opening (range_rate_mps > 0).
                bool starter_found = false;
                bool starter_opening = false;
                for (const auto& c : msg.conflicts) {
                    if (c.icao_address == traffic_episode_icao_) {
                        starter_found = true;
                        starter_opening = std::isfinite(c.range_rate_mps) && c.range_rate_mps > 0.0f;
                        break;
                    }
                }
                traffic_starter_clear_ok_ = (!starter_found) || starter_opening;
            }
        }
        if (in_episode) {
            drone_state_->set_traffic_state("RECOVERING");
        } else {
            drone_state_->set_traffic_state("");
        }
    }
    traffic_periodic_check();
}

void DroneController::traffic_periodic_check() {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    using TC = drone_interfaces::msg::TrafficConflict;

    const auto now = std::chrono::steady_clock::now();
    const uint8_t raw_nav = drone_state_->get_raw_nav_state();
    const bool armed = get_arming_state() == ArmingState::ARMED;
    const LandingState landing = drone_state_->get_landing_state();
    const bool airborne = armed && landing == LandingState::AIRBORNE;
    const DroneState::HealthData health = drone_state_->get_health();
    const std::string nav_name = raw_nav == 255
        ? nav_state_enum_to_string(drone_state_->get_nav_state())
        : drone_state_->nav_state_name(raw_nav);

    double clear_s = 20.0;
    double status_stale_s = 1.5;
    double lost_grace_s = 10.0;
    std::string recovery_mode = "rtl";
    bool bvlos_param = false;
    node_->get_parameter("traffic.clear_s", clear_s);
    node_->get_parameter("traffic.status_stale_s", status_stale_s);
    node_->get_parameter("traffic.lost_grace_s", lost_grace_s);
    node_->get_parameter("traffic.recovery", recovery_mode);
    node_->get_parameter("traffic.bvlos_mode", bvlos_param);

    if (landing == LandingState::UNKNOWN) {
        // PX4 data stale (or the land detector silent): whether the drone landed, disarmed or is still flying the
        // manoeuvre PX4 was given is unknown, and a command may not reach PX4. Keep the episode with its
        // START/RESUME/goto lockout and the surveillance-loss state as they are, command nothing, and carry on
        // from there when PX4 data returns.
        bool log_kept = false;
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            log_kept = traffic_episode_active_ && !traffic_px4_unknown_logged_;
            if (log_kept) {
                traffic_px4_unknown_logged_ = true;
            }
        }
        if (log_kept) {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s][Controller] Traffic episode kept: %s; no traffic command until PX4 data returns.",
                        name_.c_str(), landed_state_unknown(landing).c_str());
        }
        return;
    }
    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        traffic_px4_unknown_logged_ = false;
    }

    if (!airborne) {
        bool had_ep = false;
        bool no_warns = false;
        {
            std::lock_guard<std::mutex> lock(traffic_mutex_);
            traffic_airborne_since_ = std::chrono::steady_clock::time_point{};
            traffic_surveillance_lost_ = false;
            traffic_surveillance_alert_sent_ = false;
            traffic_surveillance_rtl_sent_ = false;
            had_ep = traffic_episode_active_;
            no_warns = traffic_latest_warning_icaos_.empty();
        }
        if (had_ep) {
            clear_traffic_episode(episode_end_on_ground(armed, landing).c_str());
        } else if (no_warns) {
            drone_state_->set_traffic_state("");
        }
        return;
    }

    // Track when the vehicle became armed+airborne, and evaluate surveillance freshness and episode recovery.
    bool send_recovery = false;
    uint64_t rec_gen = 0;
    TrafficCommandContext rec_ctx;
    uint8_t rec_action = (drone_core::safety::ascii_lower(recovery_mode) == "hold")
        ? TA::ACTION_HOLD
        : TA::ACTION_RTL;

    bool surv_lost = false;
    std::string surv_problem;
    double surv_lost_dur_s = 0.0;
    bool bvlos_mode = false;
    bool ep_active = false;
    drone_interfaces::msg::PatrolStatus patrol;
    const bool patrol_ok = patrol_fresh(&patrol);
    // BVLOS: PX4 no longer applying the onboard DAA arming check counts as surveillance loss.
    const std::string daa_problem = drone_core::safety::daa_gate_problem(
        patrol_ok, patrol.daa_check_registered, patrol.registration_problem, patrol_age_s());

    {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        if (traffic_airborne_since_ == std::chrono::steady_clock::time_point{}) {
            traffic_airborne_since_ = now;
        }
        bvlos_mode = bvlos_mode_topic_ || bvlos_param;
        ep_active = traffic_episode_active_;

        const double status_age_s = traffic_status_received_
            ? std::chrono::duration<double>(now - traffic_status_rx_).count()
            : std::chrono::duration<double>(now - traffic_airborne_since_).count();
        const bool status_stale = status_age_s > status_stale_s;

        if (status_stale) {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "traffic status %.1f s old", status_age_s);
            surv_lost = true;
            surv_problem = buf;
        } else if (traffic_status_received_ && !traffic_last_status_.surveillance_ok) {
            surv_lost = true;
            surv_problem = traffic_last_status_.surveillance_problem.empty()
                ? std::string("surveillance unhealthy")
                : traffic_last_status_.surveillance_problem;
        } else if (bvlos_mode && !daa_problem.empty()) {
            surv_lost = true;
            surv_problem = daa_problem;
        }

        if (surv_lost) {
            // Data loss never clears an active traffic episode.
            if (traffic_episode_active_ && traffic_episode_recovering_) {
                traffic_episode_recovering_ = false;
            }
            if (!traffic_surveillance_lost_) {
                traffic_surveillance_lost_ = true;
                traffic_surveillance_lost_since_ = now;
                traffic_surveillance_alert_sent_ = false;
                traffic_surveillance_rtl_sent_ = false;
            }
            surv_lost_dur_s = std::chrono::duration<double>(now - traffic_surveillance_lost_since_).count();
        } else {
            traffic_surveillance_lost_ = false;
            traffic_surveillance_alert_sent_ = false;
            traffic_surveillance_rtl_sent_ = false;
        }

        if (traffic_episode_active_ && traffic_episode_recovering_ && !surv_lost && !traffic_command_in_progress_) {
            const double clear_elapsed = std::chrono::duration<double>(now - traffic_clear_since_).count();
            if (clear_elapsed >= clear_s && traffic_starter_clear_ok_) {
                send_recovery = true;
                traffic_command_in_progress_ = true;
                rec_gen = ++traffic_episode_gen_;
                rec_ctx.icao_address = traffic_episode_icao_;
                rec_ctx.callsign = traffic_episode_callsign_;
                rec_ctx.prev_nav_state = nav_name;
                rec_ctx.alt_datum = TC::DATUM_UNKNOWN;
                rec_ctx.from_warning = false;
            }
        }
    }

    if (send_recovery) {
        char rbuf[96];
        std::snprintf(rbuf, sizeof(rbuf), "traffic clear for %.0f s", clear_s);
        release_control_to_px4("traffic recovery");
        send_traffic_manoeuvre(rec_gen, TA::PHASE_CLEARED, rec_action, NAN, rec_ctx, rbuf);
        return;
    }

    if (surv_lost && !ep_active) {
        drone_core::safety::TrafficDecisionInput in;
        in.armed = armed;
        in.airborne = airborne;
        in.raw_nav_state = raw_nav;
        in.px4_failsafe = health.failsafe;
        in.failsafe_reasons = health.failsafe_reasons;
        in.has_warning = false;
        in.surveillance_lost = true;
        in.surveillance_problem = surv_problem;
        in.surveillance_lost_s = surv_lost_dur_s;
        in.lost_grace_s = lost_grace_s;
        in.bvlos_mode = bvlos_mode;

        const auto dec = drone_core::safety::choose_traffic_action(in);
        if (!dec.valid) {
            return;
        }

        TrafficCommandContext ctx;
        ctx.icao_address = 0;
        ctx.prev_nav_state = nav_name;
        ctx.alt_datum = TC::DATUM_UNKNOWN;
        ctx.from_warning = false;

        if (dec.phase == TA::PHASE_ALERT_ONLY) {
            bool emit_alert = false;
            {
                std::lock_guard<std::mutex> lock(traffic_mutex_);
                if (!traffic_surveillance_alert_sent_) {
                    traffic_surveillance_alert_sent_ = true;
                    emit_alert = true;
                }
            }
            drone_state_->set_traffic_state("ALERT");
            if (emit_alert) {
                RCLCPP_WARN(node_->get_logger(), "[%s][Controller] %s", name_.c_str(), dec.reason.c_str());
                publish_traffic_avoidance(TA::PHASE_ALERT_ONLY, TA::ACTION_NONE, TA::RESULT_NOT_SENT,
                                          NAN, dec.reason, ctx);
            }
            return;
        }

        if (dec.action == TA::ACTION_RTL) {
            bool should_send_rtl = false;
            uint64_t rtl_gen = 0;
            {
                std::lock_guard<std::mutex> lock(traffic_mutex_);
                if (!traffic_surveillance_rtl_sent_ && !traffic_command_in_progress_) {
                    traffic_surveillance_rtl_sent_ = true;
                    traffic_command_in_progress_ = true;
                    rtl_gen = ++traffic_episode_gen_;
                    should_send_rtl = true;
                }
            }
            if (should_send_rtl) {
                release_control_to_px4("traffic surveillance lost");
                send_traffic_manoeuvre(rtl_gen, TA::PHASE_START, TA::ACTION_RTL, NAN, ctx, dec.reason);
            }
        }
    }
}

void DroneController::refresh_px4_params() {
    const double wall_now_s = system_wall_seconds();

    // Companion status file fallback (/var/lib/droneos/px4_companion_<drone>.json) when topic not active or updated.
    // Ignore files whose mtime or payload "stamp" is older than 15 s.
    if (!px4_companion_path_.empty()) {
        struct stat cst{};
        if (::stat(px4_companion_path_.c_str(), &cst) == 0) {
            const long long cmtime = static_cast<long long>(cst.st_mtim.tv_sec) * 1000000000LL + cst.st_mtim.tv_nsec;
            if (cmtime != px4_companion_mtime_ns_) {
                px4_companion_mtime_ns_ = cmtime;
                const double mtime_s = static_cast<double>(cst.st_mtim.tv_sec) +
                                       static_cast<double>(cst.st_mtim.tv_nsec) * 1e-9;
                if (!drone_core::safety::is_file_mtime_stale(mtime_s, wall_now_s)) {
                    std::ifstream cf(px4_companion_path_);
                    if (cf) {
                        std::ostringstream css;
                        css << cf.rdbuf();
                        apply_companion_json(css.str(), /*from_file=*/true, wall_now_s);
                    }
                }
            }
        }
    }
}

bool DroneController::px4_param(const std::string& name, double& value) const {
    CompanionStatus cs;
    {
        std::lock_guard<std::mutex> lock(companion_mutex_);
        cs = companion_status_;
    }
    const auto cv = drone_core::safety::evaluate_companion(cs, std::chrono::steady_clock::now());
    if (cv.px4_params_json.empty()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(companion_mutex_);
    if (cv.px4_params_json != px4_params_cache_json_) {
        px4_params_cache_json_ = cv.px4_params_json;
        drone_core::safety::parse_params_map(px4_params_cache_json_, px4_params_cache_);
    }
    const auto it = px4_params_cache_.find(name);
    if (it == px4_params_cache_.end()) {
        return false;
    }
    value = it->second;
    return true;
}

std::string DroneController::capabilities_json(const OnboardFreshness& fresh_now, bool with_stamp,
                                               bool fingerprint_mode) const {
    const auto now_steady = std::chrono::steady_clock::now();
    CompanionStatus cs;
    {
        std::lock_guard<std::mutex> lock(companion_mutex_);
        cs = companion_status_;
    }

    const auto cv = drone_core::safety::evaluate_companion(cs, now_steady);
    auto norm_reason = [fingerprint_mode](const std::string& r) -> std::string {
        if (!fingerprint_mode) return r;
        const auto pos = r.find(" stale (");
        return (pos == std::string::npos) ? r : (r.substr(0, pos) + " stale");
    };

    // Small and NaN-free (rosbridge). Modes: onboard PX4 external modes drone_core can start (PATROL).
    std::string j = "{\"drone\":\"" + json_escape(name_) + "\",\"drone_core_git_sha\":\"" DRONE_CORE_GIT_SHA "\"";
    j += ",\"drone_core_image_digest\":" +
         (drone_core_image_digest_.empty() ? std::string("null") : ("\"" + json_escape(drone_core_image_digest_) + "\""));
    j += ",\"drone_core_build\":\"" DRONE_CORE_BUILD "\"";
    j += ",\"px4_firmware_version\":" +
         (cv.px4_firmware_version.empty() ? std::string("null") : ("\"" + json_escape(cv.px4_firmware_version) + "\""));
    j += ",\"px4_git_sha\":" +
         (cv.px4_git_sha.empty() ? std::string("null") : ("\"" + json_escape(cv.px4_git_sha) + "\""));
    j += ",\"px4_link_ok\":" + std::string(cv.px4_link_ok ? "true" : "false");

    // Remote ID: PX4 v1.18 VehicleStatus open_drone_id_system_{present,healthy} (msg/versioned/VehicleStatus.msg:114-115)
    // (openDroneIDCheck.cpp:51-82, Commander.cpp:2759-2773,2827-2833) + optional MAVLink #12915 OPEN_DRONE_ID_ARM_STATUS.
    const DroneState::HealthData h = drone_state_->get_health();
    const auto rid = drone_core::safety::evaluate_remote_id(
        h.status_valid, h.open_drone_id_system_present, h.open_drone_id_system_healthy,
        cv, cs.odid_mav_status_ok, cs.odid_mav_error);
    j += ",\"remote_id\":{\"status_ok\":" + std::string(rid.status_ok ? "true" : "false") +
         ",\"error\":\"" + json_escape(norm_reason(rid.error)) + "\"" +
         ",\"com_arm_odid\":" + std::to_string(rid.com_arm_odid) +
         ",\"system_present\":" + std::string(rid.system_present ? "true" : "false") +
         ",\"system_healthy\":" + std::string(rid.system_healthy ? "true" : "false") +
         ",\"odid_mav_fresh\":" + std::string(rid.odid_mav_fresh ? "true" : "false") + "}";

    double disk_mb = cv.fresh ? cs.onboard_disk_free_mb : -1.0;
    if (!(std::isfinite(disk_mb) && disk_mb >= 0.0)) {
        struct statvfs vfs{};
        const std::string probe_dir = state_dir_.empty() ? "/tmp" : state_dir_;
        if (::statvfs(probe_dir.c_str(), &vfs) == 0) {
            disk_mb = (static_cast<double>(vfs.f_bavail) * static_cast<double>(vfs.f_frsize)) / (1024.0 * 1024.0);
        }
    }
    j += ",\"onboard_logger_ok\":" + std::string(cv.onboard_logger_ok ? "true" : "false");
    j += ",\"onboard_logger_reason\":\"" + json_escape(norm_reason(cv.onboard_logger_reason)) + "\"";
    if (fingerprint_mode) {
        j += ",\"onboard_disk_free_mb\":0";
    } else if (std::isfinite(disk_mb) && disk_mb >= 0.0) {
        char mb_buf[48];
        std::snprintf(mb_buf, sizeof(mb_buf), "%.1f", disk_mb);
        j += ",\"onboard_disk_free_mb\":" + std::string(mb_buf);
    } else {
        j += ",\"onboard_disk_free_mb\":null";
    }

    j += ",\"modes\":[";
    drone_interfaces::msg::PatrolStatus s;
    patrol_fresh(&s);
    const bool fresh = fresh_now.patrol;
    bool seen;
    {
        std::lock_guard<std::mutex> lock(patrol_mutex_);
        seen = patrol_rx_ != std::chrono::steady_clock::time_point{};
    }
    if (seen) {
        const bool reg = s.registered && DroneState::is_external_nav_state(s.nav_state);
        j += "{\"name\":\"" + json_escape(s.mode_name.empty() ? std::string("PATROL") : s.mode_name) + "\"";
        j += ",\"nav_state\":" + (reg ? std::to_string(s.nav_state) : std::string("null"));
        j += ",\"registered\":" + std::string(reg ? "true" : "false");
        // PX4 can drop a registration silently (drone_patrol/registration_watch.hpp); the fleet API's pre-flight
        // check and alert read these.
        j += ",\"daa_check_registered\":" + std::string(s.daa_check_registered ? "true" : "false");
        j += ",\"problem\":\"" + json_escape(s.registration_problem) + "\"";
        j += ",\"heartbeat_fresh\":" + std::string(fresh ? "true" : "false");
        j += ",\"version\":null}";   // drone_patrol does not report a version (PatrolStatus has no field)
    }
    j += "]";
    // drone_landing (LZ_CHECK + DAA_LANDING): its freshness judged here like drone_patrol's; the fleet API reads the
    // rest from its lz_status. null until it has reported once.
    j += ",\"landing\":" + (fresh_now.landing_seen ? std::string("{\"heartbeat_fresh\":") +
                                                         (fresh_now.landing ? "true" : "false") + "}"
                                         : std::string("null"));
    // Onboard nodes silent in flight (onboard_node_watch): the fleet API's critical onboard_check_lost alert.
    j += ",\"onboard_nodes_lost\":[";
    {
        std::lock_guard<std::mutex> lock(patrol_mutex_);
        for (size_t i = 0; i < onboard_nodes_lost_.size(); ++i) {
            j += (i ? ",\"" : "\"") + json_escape(onboard_nodes_lost_[i].second) + "\"";
        }
    }
    j += "]";

    j += ",\"px4_params\":" + (cv.px4_params_json.empty() ? std::string("null") : cv.px4_params_json);
    j += ",\"px4_params_reason\":\"" + json_escape(norm_reason(cv.px4_params_reason)) + "\"";
    if (with_stamp) {
        j += ",\"stamp\":" + std::to_string(node_->get_clock()->now().seconds());
    }
    return j + "}";
}

void DroneController::publish_capabilities(bool force) {
    refresh_px4_params();
    // Judged once, so the fingerprint, the log and the message agree, and onboard_node_watch knows what went out.
    OnboardFreshness fresh;
    fresh.patrol = patrol_fresh();
    fresh.landing = landing_fresh(&fresh.landing_seen);
    const std::string fingerprint = capabilities_json(fresh, false, true);
    const auto now = std::chrono::steady_clock::now();
    if (!force && fingerprint == capabilities_last_ && now - capabilities_sent_ < std::chrono::seconds(5)) {
        return;
    }
    if (fingerprint != capabilities_last_) {
        const std::string content = capabilities_json(fresh, false, false);
        RCLCPP_INFO(node_->get_logger(), "[%s][Controller] capabilities: %s", name_.c_str(), content.c_str());
    }
    capabilities_last_ = fingerprint;
    capabilities_sent_ = now;
    patrol_fresh_last_ = fresh.patrol;
    landing_fresh_last_ = fresh.landing;
    std_msgs::msg::String m;
    m.data = capabilities_json(fresh, true, false);
    capabilities_pub_->publish(m);
}

void DroneController::setup_capabilities() {
    const char* img_dig = std::getenv("DRONE_CORE_IMAGE_DIGEST");
    if (img_dig && *img_dig) {
        drone_core_image_digest_ = img_dig;
    }
    const char* dir = std::getenv("DRONEOS_PX4_PARAMS_DIR");
    const std::string state_dir = (dir && *dir) ? dir : "/var/lib/droneos";
    state_dir_ = state_dir;
    px4_companion_path_ = state_dir + "/px4_companion_" + name_ + ".json";
    capabilities_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "/" + name_ + "/capabilities", rclcpp::QoS(1).reliable().transient_local());
    companion_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/" + name_ + "/px4_companion_status", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
            companion_topic_seen_ = true;
            apply_companion_json(msg->data);
            publish_capabilities(false);
        });
    // Checked every 1 s: published at once on change, otherwise every 5 s.
    capabilities_timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() { publish_capabilities(false); });
    publish_capabilities(true);
}

bool DroneController::patrol_fresh(drone_interfaces::msg::PatrolStatus* out) const {
    std::lock_guard<std::mutex> lock(patrol_mutex_);
    if (patrol_rx_ == std::chrono::steady_clock::time_point{}) {
        return false;
    }
    if (out) {
        *out = patrol_status_;
    }
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - patrol_rx_).count() < PATROL_HEARTBEAT_TIMEOUT_S;
}

bool DroneController::patrol_available(uint8_t& nav_state) const {
    drone_interfaces::msg::PatrolStatus s;
    if (!patrol_fresh(&s) || !s.registered || !DroneState::is_external_nav_state(s.nav_state)) {
        return false;
    }
    nav_state = s.nav_state;
    return true;
}

void DroneController::send_hold(const std::string& why) {
    RCLCPP_INFO(node_->get_logger(), "[%s][Controller] %s: switching to Hold.", name_.c_str(), why.c_str());
    // DO_SET_MODE: param1=custom mode enabled, param2=AUTO (4), param3=LOITER (3)
    drone_agent_->sendVehicleCommandFull(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 4.0f, 3.0f, NAN, NAN, NAN, NAN,
        [this, why](uint8_t result) {
            if (result != 0) {
                RCLCPP_ERROR(node_->get_logger(), "[%s][Controller] Hold (%s) rejected (%u)", name_.c_str(), why.c_str(), result);
            }
        });
}

// START/RESUME via PATROL. Airborne: select PATROL, the executor goes straight to the patrol legs. On the ground:
// select PATROL, then arm; the executor takes off to the explicit altitude first (lib mode_executor.cpp:296-307).
bool DroneController::patrol_start(bool is_start, std::string& message) {
    const std::string locked = traffic_lockout_reason(is_start ? "START" : "RESUME");
    if (!locked.empty()) {
        message = locked;
        return false;
    }
    uint8_t patrol_id = 0;
    if (!patrol_available(patrol_id)) {
        message = "PATROL not available";
        return false;
    }
    const bool armed = get_arming_state() == ArmingState::ARMED;
    const LandingState landing = drone_state_->get_landing_state();
    const bool airborne = armed && landing == LandingState::AIRBORNE;
    // Not AIRBORNE means "take off first", so the landed state must be known: never command a takeoff to an
    // AMSL altitude while PX4 may be flying, nor start right after a touchdown before PX4 disarms.
    if (landing == LandingState::UNKNOWN) {
        message = "Mission refused: " + drone_state_->landed_state_problem();
        return false;
    }
    if (armed && landing == LandingState::LANDED) {
        message = "Mission refused: vehicle has landed (PX4 land detector); waiting for PX4 auto-disarm";
        return false;
    }
    float cx, cy, cz;
    if (!drone_state_->get_latest_local_position(cx, cy, cz)) {
        message = "Mission refused: no valid local position";
        return false;
    }
    // PATROL requires a valid PX4 Home (for the ground takeoff AMSL conversion and for the final Return).
    // Takeoff altitude AMSL = EKF-origin altitude - item z; PX4 Home gives the origin altitude (alt + z).
    const DroneState::HomeData home = drone_state_->get_home();
    if (!home.valid) {
        message = !airborne
            ? "Mission refused: on the ground and PX4 Home not valid for the takeoff altitude (" + home.problem + ")"
            : "Mission refused: PX4 Home not valid (" + home.problem + ")";
        return false;
    }
    const float origin_alt = airborne ? NAN : (home.alt_amsl + home.z);
    drone_interfaces::msg::PatrolPlan plan;
    std::string why;
    double mpc_xy_cruise = NAN;
    if (!drone_state_->px4_param("MPC_XY_CRUISE", mpc_xy_cruise)) {
        mpc_xy_cruise = NAN;
        RCLCPP_WARN(node_->get_logger(), "[%s][Controller] PX4 MPC_XY_CRUISE not reported: leg timeouts use the "
                    "requested cruise speed", name_.c_str());
    }
    if (!mission_manager_->start_delegated(!is_start, origin_alt, static_cast<float>(mpc_xy_cruise), plan, why)) {
        message = std::string(is_start ? "Failed to start mission: " : "Failed to resume mission: ") + why;
        return false;
    }
    if (offboard_control_->is_active()) {
        offboard_control_->stop();   // PATROL flies; drone_core's OFFBOARD stream must not linger
    }
    patrol_plan_pub_->publish(plan);
    // Give drone_patrol the plan before PX4 activates the mode (transient_local + 300 ms).
    run_after(std::chrono::milliseconds(300), [this, patrol_id, armed]() {
        if (!mission_manager_->get_mission_status().mission_running || !mission_manager_->is_delegated()) {
            return;
        }
        // VEHICLE_CMD_SET_NAV_STATE: param1 = nav_state (Commander.cpp:911-921)
        drone_agent_->sendVehicleCommand(VehicleCommand::VEHICLE_CMD_SET_NAV_STATE, static_cast<float>(patrol_id), 0.0f,
            [this, armed](uint8_t result) {
                if (result != 0) {
                    mission_manager_->fail_mission("PX4 rejected PATROL (result " + std::to_string(result) + ")", false);
                    return;
                }
                if (armed) {
                    return;
                }
                drone_agent_->sendVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f,
                    [this](uint8_t arm_result) {
                        if (arm_result != 0) {
                            mission_manager_->fail_mission("arming for PATROL rejected (result " +
                                                           std::to_string(arm_result) + ")", true);
                        }
                    });
            });
    });
    char buf[200];
    if (airborne) {
        std::snprintf(buf, sizeof(buf), "Mission %s in PX4 PATROL mode from item %u",
                      is_start ? "started" : "resumed", plan.start_item);
    } else {
        std::snprintf(buf, sizeof(buf), "Mission %s in PX4 PATROL mode from item %u: arming, takeoff to %.1f m AMSL",
                      is_start ? "started" : "resumed", plan.start_item, plan.takeoff_altitude_amsl);
    }
    message = buf;
    return true;
}

// PX4 keeps a dead external mode while it is the user's intention (ModeManagement.cpp:400-406), which blocks arming.
// On the ground and disarmed with the user intention on an external mode whose heartbeat is gone (or can_arm false),
// switch to Hold after 3 consecutive 1 Hz ticks so the vehicle can arm again.
void DroneController::external_mode_recovery() {
    const uint8_t ui = drone_state_->get_raw_user_intention();
    // only on current PX4 data: a stale vehicle_status says nothing about the mode or arming now
    const bool candidate = drone_state_->get_health().status_valid &&
                           DroneState::is_external_nav_state(ui) && get_arming_state() == ArmingState::DISARMED &&
                           drone_state_->get_landing_state() != LandingState::AIRBORNE;
    if (!candidate) {
        external_stuck_ticks_ = 0;
        return;
    }
    uint8_t patrol_id = 0;
    const bool live = patrol_available(patrol_id) && patrol_id == ui;
    const auto health = drone_state_->get_health();
    const bool can_arm = health.status_valid && health.pre_flight_checks_pass;
    // After a PATROL mission's RTL lands and disarms, PX4 falls back to the user intention (PATROL) while disarmed.
    // Leave it only while a START is in progress (mission running: PATROL selected, arm pending).
    const bool idle_in_patrol = live && !mission_manager_->get_mission_status().mission_running;
    if (live && can_arm && !idle_in_patrol) {
        external_stuck_ticks_ = 0;
        return;
    }
    if (++external_stuck_ticks_ < 3) {
        return;
    }
    external_stuck_ticks_ = -5;   // retry at most every ~8 s
    send_hold(std::string("Landed/disarmed with ") + drone_state_->nav_state_name(ui) + " selected (" +
              (!live ? "mode not running" : (!can_arm ? "can_arm=false" : "no mission running")) + ")");
}

// what vehicle_status should show after a command PX4 did not ack. nav_state numbers:
// px4_msgs 1.18.0 msg/VehicleStatus.msg:32-62; custom modes: commander/px4_custom_mode.h:44-69.
int DroneController::command_effect_seen(const px4_msgs::msg::VehicleCommand& cmd) const {
    using VC = px4_msgs::msg::VehicleCommand;
    const uint8_t nav = drone_state_->get_raw_nav_state();
    const uint8_t ui = drone_state_->get_raw_user_intention();
    if (nav == 255) return 0;
    auto mode_is = [&](int want) { return (nav == want || ui == want) ? 1 : 0; };
    switch (cmd.command) {
        case VC::VEHICLE_CMD_COMPONENT_ARM_DISARM: {
            const bool want_armed = std::lround(cmd.param1) == 1;
            return (get_arming_state() == ArmingState::ARMED) == want_armed ? 1 : 0;
        }
        case VC::VEHICLE_CMD_NAV_TAKEOFF:          return mode_is(17);
        case VC::VEHICLE_CMD_NAV_LAND:             return mode_is(18);
        case VC::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH: return mode_is(5);
        case VC::VEHICLE_CMD_DO_ORBIT:             return mode_is(21);
        case VC::VEHICLE_CMD_SET_NAV_STATE:        return mode_is(static_cast<int>(std::lround(cmd.param1)));
        case VC::VEHICLE_CMD_DO_CHANGE_ALTITUDE: {
            if (!mode_is(4) || !std::isfinite(cmd.param1)) return 0;
            const DroneState::TargetData tg = drone_state_->get_target();
            if (!tg.target_valid || !std::isfinite(tg.target_alt)) return 0;
            return std::fabs(tg.target_alt - cmd.param1) < 0.5f ? 1 : 0;
        }
        case VC::VEHICLE_CMD_DO_REPOSITION: {
            // Hold (AUTO_LOITER) with the triplet target on the requested point (Commander.cpp DO_REPOSITION -> Navigator)
            if (!mode_is(4)) return 0;
            if (!std::isfinite(cmd.param5) || !std::isfinite(cmd.param6)) return 1;
            const DroneState::TargetData tg = drone_state_->get_target();
            if (!tg.target_valid) return 0;
            const double dn = (tg.target_lat - cmd.param5) * 111320.0;
            const double de = (tg.target_lon - cmd.param6) * 111320.0 * std::cos(cmd.param5 * M_PI / 180.0);
            return std::hypot(dn, de) < 1.0 ? 1 : 0;
        }
        case VC::VEHICLE_CMD_DO_SET_MODE: {
            const int main = static_cast<int>(std::lround(cmd.param2));
            const int sub = static_cast<int>(std::lround(cmd.param3));
            switch (main) {
                case 1: return mode_is(0);    // MANUAL
                case 2: return mode_is(1);    // ALTCTL
                case 3: return mode_is(2);    // POSCTL
                case 6: return mode_is(14);   // OFFBOARD
                case 4:                       // AUTO
                    switch (sub) {
                        case 2: return mode_is(17);   // TAKEOFF
                        case 3: return mode_is(4);    // LOITER (Hold)
                        case 4: return mode_is(3);    // MISSION
                        case 5: return mode_is(5);    // RTL
                        case 6: return mode_is(18);   // LAND
                        case 9: return mode_is(20);   // PRECLAND
                        default:
                            if (sub >= 11 && sub <= 18) return mode_is(23 + (sub - 11));   // EXTERNAL1..8
                            return -1;
                    }
                default: return -1;
            }
        }
        default: return -1;   // e.g. DO_FLIGHTTERMINATION: nothing safe to infer
    }
}
