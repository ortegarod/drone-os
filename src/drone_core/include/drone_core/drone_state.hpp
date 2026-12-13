#pragma once

#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <functional>
#include <string>
#include <vector> // May need for returning bulk data
#include <map>
#include <mutex>  // May need for protecting complex data access

// Include message types needed for subscriptions
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/position_setpoint_triplet.hpp>
#include <px4_msgs/msg/mode_completed.hpp>
#include <px4_msgs/msg/home_position.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/arming_check_reply.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/unregister_ext_component.hpp>
#include <drone_interfaces/msg/mode_completed.hpp>

// Include shared state enums
#include "drone_core/utils/state_enums.hpp"
#include <drone_interfaces/msg/drone_state.hpp>

/**
 * @class DroneState
 * @brief Tracks and provides access to the drone's state via ROS 2 subscriptions.
 *
 * This class subscribes to various PX4 topics (VehicleStatus, VehicleLandDetected,
 * VehicleGlobalPosition, VehicleLocalPosition) and maintains the latest known state
 * (navigation, landing, position fix) and data (positions, velocities).
 */
class DroneState {
public:
    /**
     * @brief Construct a new Drone State object
     * @param node Pointer to the parent ROS2 node for creating subscriptions.
     * @param ns The PX4 namespace (e.g., "/fmu/").
     * @param name The drone's name (for logging context).
     */
    DroneState(rclcpp::Node* node, const std::string& ns, const std::string& name);

    /**
     * @brief Destructor for DroneState.
     * Ensures subscriptions are released.
     */
    ~DroneState();

    // --- Public Getters ---

    /** @brief Get the currently tracked navigation state. */
    NavState get_nav_state() const;

    /**
     * @brief Landed state from PX4's land detector, evaluated now.
     *
     * Source: vehicle_land_detected.landed (bridged by PX4 v1.18, dds_topics.yaml:61-63).
     *   no vehicle_status yet                  -> UNKNOWN
     *   disarmed                               -> LANDED (PX4: landed = !armed, MulticopterLandDetector.cpp:296)
     *   armed, land detector stale/missing     -> UNKNOWN
     *   armed, in air                          -> AIRBORNE
     *   armed, on ground, takeoff_time == 0    -> ON_GROUND (armed, not yet taken off)
     *   armed, on ground, takeoff_time != 0    -> LANDED (touched down, waiting for auto-disarm)
     */
    LandingState get_landing_state() const;
    /** @brief Why get_landing_state() is UNKNOWN ("" when it is known). */
    std::string landed_state_problem() const;
    /** @brief The PX4 topic the landed state comes from: "vehicle_land_detected". */
    const std::string& landed_source() const { return landed_source_; }
    // Latched on a disarm while the land detector last said "in air" (fresh), or while the landed state was unknown
    // and PX4 gave a forced-stop reason (kill switch, failsafe disarm such as the failure detector's). PX4 itself cannot report this:
    // its land detector says landed whenever disarmed (MulticopterLandDetector.cpp:296). Cleared on the next arm.
    bool disarmed_in_air() const;
    // vehicle_status.latest_disarming_reason name at the last disarm seen (e.g. "KILL_SWITCH"); "" before any
    std::string last_disarm_reason() const;
    static std::string disarm_reason_name(uint8_t reason);
    // The land detector input counts as stale after this long (PX4 publishes vehicle_land_detected on every change
    // and at least once a second, LandDetector.cpp:144-170)
    static constexpr int64_t LANDED_STATE_STALE_NS = 3000000000LL;
    // A disarm this soon after the land detector last said "in air" counts as in the air (covers the EKF2 delay,
    // EKF2_DELAY_MAX default 200 ms, with which PX4's own post-disarm "landed" may arrive before the disarm)
    static constexpr int64_t DISARM_IN_AIR_WINDOW_NS = 500000000LL;

    /** @brief Get the currently tracked position fix state. */
    PositionFixState get_position_fix_state() const;

    /** @brief Get the currently tracked arming state. */
    ArmingState get_arming_state() const;

    /**
     * @brief Get the latest received global position.
     * @param lat Latitude (degrees).
     * @param lon Longitude (degrees).
     * @param alt Altitude AMSL (meters).
     * @return True if lat/lon and alt data are currently considered valid, false otherwise.
     */
    bool get_latest_global_position(double& lat, double& lon, float& alt) const;
    /** Height above WGS84 ellipsoid (m) from vehicle_global_position.alt_ellipsoid; NaN when global position is invalid. */
    float get_latest_altitude_ellipsoid() const;
    // Why get_latest_global_position() is false ("" when it is valid)
    std::string global_position_problem() const;
    void set_traffic_state(const std::string& state);
    std::string get_traffic_state() const;
    /** True if no VehicleLocalPosition has arrived for more than LOCAL_POS_STALE_NS (or none yet). */
    bool is_local_position_stale() const;

    /**
     * @brief Get the latest received local position.
     * @param x Local X position (meters, NED).
     * @param y Local Y position (meters, NED).
     * @param z Local Z position (meters, NED).
     * @return True if xy and z data are currently considered valid, false otherwise.
     */
    bool get_latest_local_position(float& x, float& y, float& z) const;

    /**
     * @brief Get the latest received local velocity.
     * @param vx Local X velocity (m/s, NED).
     * @param vy Local Y velocity (m/s, NED).
     * @param vz Local Z velocity (m/s, NED).
     * @return True if v_xy and v_z data are currently considered valid, false otherwise.
     */
    bool get_latest_local_velocity(float& vx, float& vy, float& vz) const;

    /**
     * @brief Get the latest received local heading (yaw).
     * @return The latest yaw angle in radians (North=0, East=PI/2). Returns NAN if not available/valid.
     */
    float get_latest_local_yaw() const;

    /**
     * @brief Get the latest compass heading.
     * @return The latest compass heading in degrees (0-360, 0=North). Returns NAN if not available/valid.
     */
    float get_latest_compass_heading() const;

    // Telemetry data structures
    struct BatteryData {
        float voltage = 0.0f;
        float current = 0.0f;
        float remaining = 0.0f;
        float time_remaining = 0.0f;
        float temperature = 0.0f;
        std::string warning = "UNKNOWN";
        bool valid = false;
        rclcpp::Time timestamp;
    };

    struct GpsData {
        std::string fix_type = "UNKNOWN";
        uint8_t satellites_used = 0;
        float hdop = NAN;
        float vdop = NAN;
        float accuracy_horizontal = NAN;
        float accuracy_vertical = NAN;
        bool jamming_detected = false;
        bool spoofing_detected = false;
        bool valid = false;
        int64_t rx_steady_ns = 0;
        rclcpp::Time timestamp;
    };

    struct FailsafeData {
        bool manual_control_lost = false;
        bool gcs_connection_lost = false;
        bool geofence_breached = false;
        bool battery_warning = false;
        bool battery_unhealthy = false;
        bool wind_limit_exceeded = false;
        bool flight_time_limit_exceeded = false;
        float system_health_score = 0.0f;
        std::vector<std::string> active_warnings;
        std::vector<std::string> critical_failures;
        bool valid = false;
        rclcpp::Time timestamp;
    };

    struct TelemetryData {
        float rc_signal_strength = 0.0f;
        bool rc_signal_valid = false;
        float telemetry_link_quality = 0.0f;
        float packet_loss_rate = 0.0f;
        bool valid = false;
        rclcpp::Time timestamp;
    };

    struct WindData {
        float speed = 0.0f;
        float direction = 0.0f;
        bool valid = false;
        rclcpp::Time timestamp;
    };

    // Telemetry getters
    bool get_battery_data(BatteryData& data) const;
    bool get_gps_data(GpsData& data) const;
    bool get_failsafe_data(FailsafeData& data) const;
    bool get_telemetry_data(TelemetryData& data) const;
    bool get_wind_data(WindData& data) const;
    // s since PX4 detected takeoff (vehicle_status.timestamp - takeoff_time, as PX4's flightTimeCheck.cpp:38-40)
    // while armed and taken off; else 0
    uint32_t get_flight_time_elapsed() const;
    // s: live PX4 COM_FLT_TIME_MAX when > 0; 0 = no PX4 limit (COM_FLT_TIME_MAX <= 0, PX4 default -1) or not reported
    uint32_t get_flight_time_limit() const;

    // Live PX4 parameters (DroneController::px4_param: companion probe, 15 s freshness). Returns false when the
    // parameter is not reported; every caller treats that as "unknown", never as a PX4 default.
    using Px4ParamSource = std::function<bool(const std::string& name, double& value)>;
    void set_px4_param_source(Px4ParamSource source);
    bool px4_param(const std::string& name, double& value) const;

    // PX4-native health (vehicle_status / failsafe_flags)
    struct HealthData {
        bool status_valid = false;
        bool failsafe = false;                     // vehicle_status.failsafe
        bool pre_flight_checks_pass = false;       // vehicle_status.pre_flight_checks_pass
        bool open_drone_id_system_present = false; // vehicle_status.open_drone_id_system_present (VehicleStatus.msg:126)
        bool open_drone_id_system_healthy = false; // vehicle_status.open_drone_id_system_healthy (VehicleStatus.msg:127)
        std::string nav_state_user_intention = "UNKNOWN";
        bool flags_valid = false;
        std::vector<std::string> failsafe_reasons; // active failsafe_flags (manual control filtered if COM_RC_IN_MODE==4)
        bool local_position_invalid = true;
        bool global_position_invalid = true;
        bool home_position_invalid = true;
        bool battery_low_remaining_time = false;
        bool battery_unhealthy = false;            // failsafe_flags.battery_unhealthy
        uint8_t battery_warning = 0;               // failsafe_flags.battery_warning (BatteryStatus levels)
    };
    // Fields from vehicle_status are invalid (status_valid false) and those from failsafe_flags too (flags_valid
    // false) when their last message is older than PX4_DATA_STALE_NS.
    HealthData get_health() const;

    // PX4 data freshness. Commander publishes vehicle_status (Commander.cpp:2130-2145) and failsafe_flags
    // (HealthAndArmingChecks.cpp:109) at least every 500 ms, on a 100 ms loop; PX4 v1.18 bridges both at up to 5 Hz
    // (uxrce_dds_client/dds_topics.yaml:33-35, :92-94). 1.5 s is the longest normal gap (600 ms) with one message
    // lost on the link (1.2 s) plus margin: past it, PX4 data is not arriving.
    static constexpr int64_t PX4_DATA_STALE_NS = 1500000000LL;
    // battery_status is bridged at 1 Hz (dds_topics.yaml:21-23): one lost sample is a 2 s gap; 3 s adds the margin.
    static constexpr int64_t BATTERY_STALE_NS = 3000000000LL;
    // Seconds since the last vehicle_status; -1 before the first one.
    float px4_data_age_s() const;
    // Why PX4-derived state is not current ("" when vehicle_status, failsafe_flags and battery_status are fresh).
    std::string px4_data_problem() const;

    // attitude (vehicle_attitude) and EKF position health (estimator_status_flags)
    struct AttitudeHealth {
        float roll_deg = NAN;
        float pitch_deg = NAN;
        bool position_trusted = false;
        std::vector<std::string> estimator_warnings;
    };
    AttitudeHealth get_attitude_health() const;

    // PX4's Home (the point RTL, geofence distance/height limits and relative-altitude missions use), from
    // <ns>out/home_position_v1 (PX4 v1.18 dds_topics.yaml:103-105). Commander publishes it only when Home changes
    // (HomePosition.cpp:136-137, :207-288, :395-402), so its age says nothing: Home stays what PX4 last said, and a
    // dead link shows in px4_data_problem() instead.
    struct HomeData {
        bool valid = false;            // last message has valid_hpos, valid_alt and valid_lpos
        std::string problem;           // why !valid ("" when valid)
        double lat = NAN, lon = NAN;   // deg (last received; NaN before the first message)
        float alt_amsl = NAN;          // m AMSL
        float x = NAN, y = NAN, z = NAN;  // m, local NED (EKF origin) at the time PX4 set Home
        uint32_t update_count = 0;     // PX4's counter; changes when Home moves
    };
    HomeData get_home() const;
    // home.z - local z (m, up positive); NaN unless both `home` and the local position are valid
    float height_above_home(const HomeData& home) const;
    // raw PX4 nav_state / nav_state_user_intention (255 = none yet) and the PATROL external mode's id
    uint8_t get_raw_nav_state() const { return raw_nav_state_.load(); }
    uint8_t get_raw_user_intention() const { return raw_user_intention_.load(); }
    void set_patrol_nav_state(uint8_t id) { patrol_nav_state_.store(id); }
    uint8_t get_patrol_nav_state() const { return patrol_nav_state_.load(); }
    static bool is_external_nav_state(uint8_t raw) { return raw >= 23 && raw <= 30; }  // VehicleStatus.msg EXTERNAL1..8
    // Name for DroneState.nav_state etc.: the PATROL mode's id -> "PATROL", other external modes -> "EXTERNAL<n>"
    std::string nav_state_name(uint8_t raw) const;
    // Local NED (metres, EKF origin) -> lat/lon with PX4's MapProjection::reproject (lib/geo/geo.cpp:90-110)
    bool local_to_global(float north, float east, double& lat, double& lon) const;
    // Latest position_setpoint_triplet.current (lat/lon) and its arrival time (steady ns)
    bool get_triplet_current(double& lat, double& lon, int64_t& rx_ns) const;

    // Where PX4 is heading: latest position_setpoint_triplet (dds_topics.yaml:38; px4_msgs PositionSetpoint.msg)
    struct TargetData {
        bool target_valid = false;
        double target_lat = NAN, target_lon = NAN;
        float target_alt = NAN;          // AMSL
        std::string target_type = "NONE";
        float target_loiter_radius = 0.0f;
        bool next_valid = false;
        double next_lat = NAN, next_lon = NAN;
    };
    TargetData get_target() const;

private:
    // --- ROS Communication ---
    rclcpp::Node* node_; ///< Pointer to the parent ROS node
    std::string ns_;     ///< PX4 namespace
    std::string name_;   ///< Drone name for logging

    // Publisher for aggregated drone state (for web UI via rosbridge)
    rclcpp::Publisher<drone_interfaces::msg::DroneState>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    void publish_state();

    // Subscriptions
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr global_pos_sub_;
    // steady_clock ns of the last VehicleGlobalPosition; 0 = never received. Global position is reported
    // invalid when older than GLOBAL_POS_STALE_NS (PX4 stops publishing it when it loses the estimate).
    std::atomic<int64_t> last_global_pos_ns_{0};
    static constexpr int64_t GLOBAL_POS_STALE_NS = 1000000000LL;
    std::atomic<int64_t> last_local_pos_ns_{0};  // same rule for VehicleLocalPosition (waypoint completion uses it)
    static constexpr int64_t LOCAL_POS_STALE_NS = 1000000000LL;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_pos_sub_;
    // VehicleAttitude subscription removed - using heading from VehicleLocalPosition
    rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
    rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gps_sub_;
    rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_sub_;
    rclcpp::Subscription<px4_msgs::msg::PositionSetpointTriplet>::SharedPtr triplet_sub_;

    mutable std::mutex health_mutex_;
    HealthData health_;
    // External arming checks (px4_ros2 modes and plain checks) as PX4 registered them, by arming check id, and what
    // each last answered. PX4 v1.18 counts a newly registered check's missing first reply as a refusal with no
    // event: externalChecks.cpp:56-82 keeps the slot's old reply buffer or zero-fills a new one, :115-221 evaluates
    // it. A check's own refusal reaches only MAVLink, as an event. vehicle_status and failsafe_flags name neither.
    // Guarded by health_mutex_.
    struct ExternalCheck {
        std::string name;
        bool replied = false;       // a reply arrived since PX4 registered it
        bool can_arm = true;        // its last reply's can_arm_and_run
        bool mask_seen = false;     // seen in ArmingCheckRequest.valid_registrations_mask
        int64_t registered_ns = 0;  // steady_clock ns when recorded (grace for out-of-order request)
    };
    std::map<int, ExternalCheck> external_checks_;
    uint32_t ext_valid_mask_{0};
    bool ext_mask_seen_{false};
    std::vector<std::string> external_check_refusals() const;
    // EKF2 faults PX4's estimatorCheck turns into an arming refusal (named only in PX4's own log otherwise)
    std::vector<std::string> estimator_arming_refusals() const;
    rclcpp::Subscription<px4_msgs::msg::ArmingCheckRequest>::SharedPtr ext_request_sub_;
    rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr ext_register_sub_;
    rclcpp::Subscription<px4_msgs::msg::UnregisterExtComponent>::SharedPtr ext_unregister_sub_;
    rclcpp::Subscription<px4_msgs::msg::ArmingCheckReply>::SharedPtr ext_reply_sub_;
    mutable std::mutex ref_target_mutex_;  // EKF origin (ref_*), triplet_* and target_
    bool ref_valid_{false};
    double ref_lat_{0.0}, ref_lon_{0.0};
    double triplet_lat_{NAN}, triplet_lon_{NAN};
    TargetData target_;
    rclcpp::Subscription<px4_msgs::msg::ModeCompleted>::SharedPtr mode_completed_sub_;
    rclcpp::Publisher<drone_interfaces::msg::ModeCompleted>::SharedPtr mode_completed_pub_;
    // De-dup of PX4 mode_completed bursts (PX4 v1.18 land.cpp:93-122 and rtl_direct.cpp:120-122 re-publish every
    // navigator cycle while finished)
    uint8_t last_mc_nav_state_{255};
    uint8_t last_mc_result_{255};
    uint64_t last_mc_px4_us_{0};
    int64_t triplet_rx_ns_{0};

    rclcpp::Subscription<px4_msgs::msg::HomePosition>::SharedPtr home_sub_;
    rclcpp::Subscription<px4_msgs::msg::HomePosition>::SharedPtr home_fallback_sub_;   // home_publisher, until PX4's
    std::atomic<bool> px4_home_seen_{false};
    void home_position_callback(const px4_msgs::msg::HomePosition::SharedPtr msg);
    void log_home_transition();   // from the publish timer: logs once when Home becomes valid / invalid
    int home_logged_valid_{-1};   // publish timer only: -1 nothing logged yet, else last logged validity

    // --- State Variables (Atomic for thread safety) ---
    std::atomic<NavState> current_nav_state_{NavState::UNKNOWN};
    std::atomic<uint8_t> raw_nav_state_{255};
    std::atomic<uint8_t> raw_user_intention_{255};
    std::atomic<uint8_t> patrol_nav_state_{0};
    std::atomic<LandingState> current_landing_state_{LandingState::UNKNOWN};
    std::atomic<PositionFixState> current_pos_fix_state_{PositionFixState::UNKNOWN};
    std::atomic<ArmingState> current_arming_state_{ArmingState::UNKNOWN};
    std::atomic<bool> heading_good_for_control_{false};
    std::atomic<float> latest_eph_{0.0f};
    std::atomic<float> latest_epv_{0.0f};
    std::atomic<bool> latest_dead_reckoning_{false};
    std::atomic<float> latest_compass_heading_{NAN}; // Compass heading in degrees (0-360, 0=North)

    // Guards global position (latest_lat_/lon_/alt_), local position and velocity
    // (latest_local_x_..vz_), local heading (latest_local_yaw_), their validity flags
    // (lat_lon_valid_, alt_valid_, xy_valid_, z_valid_, v_xy_valid_, v_z_valid_) and PX4 Home (home_*).
    mutable std::mutex data_mutex_;
    double latest_lat_{0.0};
    double latest_lon_{0.0};
    float latest_alt_{0.0f};
    float latest_alt_ellipsoid_{NAN};
    std::string traffic_state_;
    bool lat_lon_valid_{false};
    bool alt_valid_{false};
    float latest_local_x_{0.0f};
    float latest_local_y_{0.0f};
    float latest_local_z_{0.0f};
    float latest_local_vx_{0.0f};
    float latest_local_vy_{0.0f};
    float latest_local_vz_{0.0f};
    float latest_local_yaw_{NAN};
    bool xy_valid_{false};
    bool z_valid_{false};
    bool v_xy_valid_{false};
    bool v_z_valid_{false};
    // PX4 Home (home_position), also under data_mutex_
    bool home_flags_ok_{false};   // valid_hpos && valid_alt && valid_lpos
    bool home_hpos_{false}, home_alt_ok_{false}, home_lpos_{false};
    double home_lat_{NAN}, home_lon_{NAN};
    float home_alt_{NAN}, home_x_{NAN}, home_y_{NAN}, home_z_{NAN};
    uint32_t home_update_count_{0};
    int64_t home_rx_ns_{0};       // steady_clock ns of the last home_position; 0 = never

    // --- Telemetry Data ---
    mutable std::mutex battery_mutex_;
    mutable std::mutex gps_mutex_;
    mutable std::mutex failsafe_mutex_;
    mutable std::mutex telemetry_mutex_;
    mutable std::mutex wind_mutex_;

    BatteryData battery_data_;
    GpsData gps_data_;
    FailsafeData failsafe_data_;
    TelemetryData telemetry_data_;
    WindData wind_data_;

    mutable std::mutex px4_param_mutex_;
    Px4ParamSource px4_param_source_;

    // steady_clock ns of the last vehicle_status, failsafe_flags and battery_status; 0 = never
    std::atomic<int64_t> status_rx_ns_{0};
    std::atomic<int64_t> flags_rx_ns_{0};
    std::atomic<int64_t> battery_rx_ns_{0};
    static bool px4_fresh(int64_t rx_ns, int64_t now_ns) { return rx_ns != 0 && now_ns - rx_ns <= PX4_DATA_STALE_NS; }
    static bool battery_fresh(int64_t rx_ns, int64_t now_ns) { return rx_ns != 0 && now_ns - rx_ns <= BATTERY_STALE_NS; }

    // Inputs of get_landing_state() (landed_mutex_)
    mutable std::mutex landed_mutex_;
    bool status_rx_{false};
    bool status_armed_{false};
    uint64_t takeoff_time_us_{0};     // vehicle_status.takeoff_time (PX4 µs; 0 = not taken off since arming)
    uint64_t status_timestamp_us_{0}; // vehicle_status.timestamp (same PX4 clock)
    bool in_air_{false};
    int64_t in_air_rx_ns_{0};         // steady_clock ns of the last land detector input; 0 = never
    int64_t in_air_true_ns_{0};       // steady_clock ns of the last input that said "in air"; 0 = never
    bool disarmed_in_air_{false};
    std::string last_disarm_reason_;
    const std::string landed_source_{"vehicle_land_detected"};
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
    LandingState compute_landing_state(int64_t now_ns) const;   // caller holds landed_mutex_
    std::string landed_problem_locked(int64_t now_ns) const;    // caller holds landed_mutex_
    void on_in_air(bool in_air);
    void update_landing_state();      // re-evaluates get_landing_state() and logs transitions

    // --- Private Callbacks ---
    void vehicle_status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
    void vehicle_global_position_callback(const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg);
    void vehicle_local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
    // vehicle_attitude_callback removed - using heading from VehicleLocalPosition
    void battery_status_callback(const px4_msgs::msg::BatteryStatus::SharedPtr msg);
    void sensor_gps_callback(const px4_msgs::msg::SensorGps::SharedPtr msg);
    void failsafe_flags_callback(const px4_msgs::msg::FailsafeFlags::SharedPtr msg);
    void vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);
    void estimator_flags_callback(const px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg);
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
    rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr estimator_flags_sub_;
    mutable std::mutex att_mutex_;
    float roll_deg_ = NAN, pitch_deg_ = NAN;
    bool est_flags_valid_ = false;
    bool est_position_ok_ = false;
    std::vector<std::string> est_warnings_;
    bool est_mag_fault_ = false;
    bool est_gps_yaw_fault_ = false;
    std::chrono::steady_clock::time_point est_rx_{};

    // --- Private Helper Functions (State Conversion) ---
    // (Definitions will be in drone_state.cpp)
    NavState uint8_t_to_nav_state(uint8_t px4_state) const;
    PositionFixState msg_to_position_fix_state(const px4_msgs::msg::VehicleGlobalPosition& msg);
    ArmingState uint8_t_to_arming_state(uint8_t px4_arming_state);
};
