#include "drone_core/drone_state.hpp"
#include <chrono> // For chrono_literals
#include <cmath>  // For std::abs, std::sqrt, M_PI
#include <algorithm>

using namespace std::chrono_literals;

// Max PX4 position error estimate (1 sigma, meters) for global position to count as valid
static constexpr float HORIZONTAL_ACCURACY_THRESHOLD = 5.0f;
static constexpr float VERTICAL_ACCURACY_THRESHOLD = 10.0f;

// Worse of battery_status.warning (string) and failsafe_flags.battery_warning (BatteryStatus levels 0-3)
static std::string worst_battery_warning(const std::string& current, uint8_t flags_level) {
    static const char* names[] = {"NONE", "LOW", "CRITICAL", "EMERGENCY"};
    int cur = -1;
    for (int i = 0; i < 4; ++i) if (current == names[i]) cur = i;
    const int lvl = flags_level <= 3 ? flags_level : -1;
    const int worst = std::max(cur, lvl);
    return worst < 0 ? current : names[worst];
}

DroneState::DroneState(rclcpp::Node* node, const std::string& ns, const std::string& name)
    : node_(node), ns_(ns), name_(name)
{
    // Use relaxed memory order for atomic stores/loads where strict ordering isn't critical
    auto relaxed = std::memory_order_relaxed;

    // Initialize state variables
    current_nav_state_.store(NavState::UNKNOWN, relaxed);
    current_landing_state_.store(LandingState::UNKNOWN, relaxed);
    current_pos_fix_state_.store(PositionFixState::UNKNOWN, relaxed);
    current_arming_state_.store(ArmingState::UNKNOWN, relaxed);

    // Initialize Subscriptions
    std::string status_topic = ns_ + "out/vehicle_status";
    status_sub_ = node_->create_subscription<px4_msgs::msg::VehicleStatus>(
        status_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) { this->vehicle_status_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), status_topic.c_str());

    std::string global_pos_topic = ns_ + "out/vehicle_global_position";
    global_pos_sub_ = node_->create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
        global_pos_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg) { this->vehicle_global_position_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), global_pos_topic.c_str());

    std::string local_pos_topic = ns_ + "out/vehicle_local_position";
    local_pos_sub_ = node_->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        local_pos_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) { this->vehicle_local_position_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), local_pos_topic.c_str());

    // VehicleAttitude subscription removed - using heading from VehicleLocalPosition instead

    // Additional telemetry subscriptions
    std::string battery_topic = ns_ + "out/battery_status";
    battery_sub_ = node_->create_subscription<px4_msgs::msg::BatteryStatus>(
        battery_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::BatteryStatus::SharedPtr msg) { this->battery_status_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), battery_topic.c_str());

    // PX4 v1.15.4 bridges SensorGps as out/vehicle_gps_position (dds_topics.yaml:62-63); out/sensor_gps does not exist.
    std::string gps_topic = ns_ + "out/vehicle_gps_position";
    gps_sub_ = node_->create_subscription<px4_msgs::msg::SensorGps>(
        gps_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::SensorGps::SharedPtr msg) { this->sensor_gps_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), gps_topic.c_str());

    std::string failsafe_topic = ns_ + "out/failsafe_flags";
    failsafe_sub_ = node_->create_subscription<px4_msgs::msg::FailsafeFlags>(
        failsafe_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::FailsafeFlags::SharedPtr msg) { this->failsafe_flags_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), failsafe_topic.c_str());

    // attitude (dds_topics.yaml:50) and EKF status flags (dds_topics.yaml:26)
    attitude_sub_ = node_->create_subscription<px4_msgs::msg::VehicleAttitude>(
        ns_ + "out/vehicle_attitude", rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::VehicleAttitude::SharedPtr msg) { this->vehicle_attitude_callback(msg); });
    estimator_flags_sub_ = node_->create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
        ns_ + "out/estimator_status_flags", rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg) { this->estimator_flags_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %sout/vehicle_attitude, %sout/estimator_status_flags",
                name_.c_str(), ns_.c_str(), ns_.c_str());

    // Landed state source. PX4 v1.15.4 does not bridge vehicle_land_detected (dds_topics.yaml); its landed bit
    // reaches us as estimator_status_flags.cs_in_air. PX4 v1.18 bridges vehicle_land_detected (dds_topics.yaml:61).
    if (!node_->has_parameter("landed_source")) {
        node_->declare_parameter<std::string>("landed_source", "estimator_status_flags");
    }
    std::string source = node_->get_parameter("landed_source").as_string();
    if (source != "estimator_status_flags" && source != "vehicle_land_detected") {
        RCLCPP_WARN(node_->get_logger(), "[%s][State] landed_source '%s' unknown; using estimator_status_flags",
                    name_.c_str(), source.c_str());
        source = "estimator_status_flags";
    }
    landed_source_ = source;
    if (landed_source_ == "vehicle_land_detected") {
        land_detected_sub_ = node_->create_subscription<px4_msgs::msg::VehicleLandDetected>(
            ns_ + "out/vehicle_land_detected", rclcpp::QoS(1).best_effort(),
            [this](const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) { on_in_air(!msg->landed); });
    }
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Landed state from %sout/%s", name_.c_str(), ns_.c_str(),
                landed_source_.c_str());

    // out/telemetry_status and out/wind are not bridged on PX4 v1.15.4 (dds_topics.yaml); fields stay 0 (deprecated).

    std::string triplet_topic = ns_ + "out/position_setpoint_triplet";  // dds_topics.yaml:38
    triplet_sub_ = node_->create_subscription<px4_msgs::msg::PositionSetpointTriplet>(
        triplet_topic,
        rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::PositionSetpointTriplet::SharedPtr msg) {
            static const char* kTypes[] = {"POSITION", "VELOCITY", "LOITER", "TAKEOFF", "LAND", "IDLE"};  // PositionSetpoint.msg:5-10
            std::lock_guard<std::mutex> lock(ref_target_mutex_);
            target_.target_valid = msg->current.valid;
            target_.target_lat = msg->current.lat;
            target_.target_lon = msg->current.lon;
            target_.target_alt = msg->current.alt;
            target_.target_type = msg->current.type <= 5 ? kTypes[msg->current.type] : "TYPE_" + std::to_string(msg->current.type);
            target_.target_loiter_radius = msg->current.loiter_radius;
            target_.next_valid = msg->next.valid;
            target_.next_lat = msg->next.lat;
            target_.next_lon = msg->next.lon;
            if (msg->current.valid) {
                triplet_lat_ = msg->current.lat;
                triplet_lon_ = msg->current.lon;
                triplet_rx_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
            }
        });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), triplet_topic.c_str());

    // PX4 Home: same topic and type as PX4 v1.18's bridge (dds_topics.yaml:103); home_publisher on v1.15.4
    std::string home_topic = ns_ + "out/home_position";
    home_sub_ = node_->create_subscription<px4_msgs::msg::HomePosition>(
        home_topic, rclcpp::QoS(1).best_effort(),
        [this](const px4_msgs::msg::HomePosition::SharedPtr msg) { this->home_position_callback(msg); });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), home_topic.c_str());

    // Mode completion events (dds_topics.yaml:17) re-published as /<drone>/mode_completed
    mode_completed_pub_ = node_->create_publisher<drone_interfaces::msg::ModeCompleted>(
        "/" + name_ + "/mode_completed", rclcpp::QoS(10).reliable());
    std::string mc_topic = ns_ + "out/mode_completed";
    mode_completed_sub_ = node_->create_subscription<px4_msgs::msg::ModeCompleted>(
        mc_topic, rclcpp::QoS(10).best_effort(),
        [this](const px4_msgs::msg::ModeCompleted::SharedPtr msg) {
            // PX4 v1.15.4 Land::on_active() (src/modules/navigator/land.cpp:93-96) calls mode_completed(AUTO_LAND) on
            // every navigator cycle while land_detected.landed, without the "!finished" guard Takeoff has
            // (takeoff.cpp:67), so one landing arrives as ~40 copies (~20 Hz until auto-disarm). Forward only the
            // first of a burst: same nav_state + result with < 0.5 s (PX4 time) since the previous copy is a repeat.
            // The gap rolls forward with every copy, so a long burst stays one event; a later landing is new.
            const bool same = msg->nav_state == last_mc_nav_state_ && msg->result == last_mc_result_;
            const bool repeat = same && msg->timestamp >= last_mc_px4_us_ &&
                                msg->timestamp - last_mc_px4_us_ < 500000ULL;
            last_mc_nav_state_ = msg->nav_state;
            last_mc_result_ = msg->result;
            last_mc_px4_us_ = msg->timestamp;
            if (repeat) {
                return;
            }
            drone_interfaces::msg::ModeCompleted ev;
            ev.stamp = node_->get_clock()->now();
            ev.drone = name_;
            ev.nav_state = msg->nav_state;
            ev.mode = nav_state_name(msg->nav_state);
            ev.result_code = msg->result;
            ev.result = msg->result == 0 ? "SUCCESS" : (msg->result == 100 ? "FAILURE_OTHER" : "RESULT_" + std::to_string(msg->result));
            RCLCPP_INFO(node_->get_logger(), "[%s][State] PX4 mode completed: %s -> %s", name_.c_str(), ev.mode.c_str(), ev.result.c_str());
            mode_completed_pub_->publish(ev);
        });
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscribed to %s", name_.c_str(), mc_topic.c_str());

    // Initialize telemetry data
    battery_data_.valid = false;
    gps_data_.valid = false;
    failsafe_data_.valid = false;
    telemetry_data_.valid = false;
    wind_data_.valid = false;

    // Create publisher for aggregated drone state
    std::string state_topic = "/" + name_ + "/drone_state";
    state_pub_ = node_->create_publisher<drone_interfaces::msg::DroneState>(
        state_topic, rclcpp::QoS(10).best_effort());
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Publishing to %s", name_.c_str(), state_topic.c_str());

    // Create timer to publish state at 10Hz
    publish_timer_ = node_->create_wall_timer(
        100ms, std::bind(&DroneState::publish_state, this));
}

/**
 * @brief Destructor for DroneState.
 */
DroneState::~DroneState() {
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Destructor called. Releasing subscriptions...", name_.c_str());
    status_sub_.reset();
    global_pos_sub_.reset();
    local_pos_sub_.reset();
    battery_sub_.reset();
    gps_sub_.reset();
    failsafe_sub_.reset();
    triplet_sub_.reset();
    home_sub_.reset();
    mode_completed_sub_.reset();
    RCLCPP_INFO(node_->get_logger(), "[%s][State] Subscriptions released.", name_.c_str());
}

// --- Callbacks ---

void DroneState::vehicle_status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    // --- Navigation State ---
    raw_nav_state_.store(msg->nav_state);
    raw_user_intention_.store(msg->nav_state_user_intention);
    NavState new_nav_state = uint8_t_to_nav_state(msg->nav_state);
    NavState previous_nav_state = current_nav_state_.exchange(new_nav_state, std::memory_order_relaxed);

    if (new_nav_state != previous_nav_state) {
        RCLCPP_INFO(node_->get_logger(),
                    "[%s][State] Navigation State changed: %s -> %s",
                    name_.c_str(),
                    nav_state_enum_to_string(previous_nav_state).c_str(),
                    nav_state_enum_to_string(new_nav_state).c_str());
    }

    // --- Arming State ---
    ArmingState new_arming_state = uint8_t_to_arming_state(msg->arming_state);
    ArmingState previous_arming_state = current_arming_state_.exchange(new_arming_state, std::memory_order_relaxed);

    if (new_arming_state != previous_arming_state) {
         RCLCPP_INFO(node_->get_logger(),
                    "[%s][State] Arming State changed: %s -> %s",
                    name_.c_str(),
                    arming_state_enum_to_string(previous_arming_state).c_str(),
                    arming_state_enum_to_string(new_arming_state).c_str());
    }

    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        health_.status_valid = true;
        health_.failsafe = msg->failsafe;                              // VehicleStatus.msg:100
        health_.pre_flight_checks_pass = msg->pre_flight_checks_pass;  // VehicleStatus.msg:138
        health_.open_drone_id_system_present = msg->open_drone_id_system_present;  // VehicleStatus.msg:126
        health_.open_drone_id_system_healthy = msg->open_drone_id_system_healthy;  // VehicleStatus.msg:127
        health_.nav_state_user_intention = nav_state_name(msg->nav_state_user_intention);
    }

    // takeoff_time is set on "Takeoff detected" and cleared on disarm (Commander.cpp:2093-2098, 656); it only
    // tells ON_GROUND (armed, not yet taken off) from LANDED (touched down) when the land detector says landed.
    const bool armed = msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    bool latched = false, disarmed = false;
    std::string reason;
    {
        const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(landed_mutex_);
        const bool was_armed = status_rx_ && status_armed_;
        const LandingState before = compute_landing_state(now);
        if (was_armed && !armed) {
            const uint8_t r = msg->latest_disarming_reason;
            const bool forced_stop = r == DISARM_KILL_SWITCH || r == DISARM_LOCKDOWN || r == DISARM_FAILURE_DETECTOR;
            disarmed = true;
            last_disarm_reason_ = disarm_reason_name(r);
            reason = last_disarm_reason_;
            // PX4 refuses a normal disarm in the air (Commander.cpp:625-650), so this is a forced one. The disarm
            // itself makes the land detector say "landed" (landed = !armed); if that reached us first, "in air"
            // a moment ago still counts (not for AUTO_DISARM_LAND, which PX4 only does COM_DISARM_LAND after landing).
            const bool just_in_air = in_air_true_ns_ != 0 && now - in_air_true_ns_ <= DISARM_IN_AIR_WINDOW_NS &&
                                     r != DISARM_AUTO_DISARM_LAND;
            latched = before == LandingState::AIRBORNE || just_in_air ||
                      (before == LandingState::UNKNOWN && forced_stop);
            disarmed_in_air_ = latched;
        } else if (!was_armed && armed) {
            disarmed_in_air_ = false;
        }
        status_rx_ = true;
        status_armed_ = armed;
        takeoff_time_us_ = msg->takeoff_time;
        status_timestamp_us_ = msg->timestamp;
    }
    if (latched) {
        RCLCPP_ERROR(node_->get_logger(), "[%s][State] DISARMED IN AIR: PX4 disarmed while in the air (reason %s)",
                     name_.c_str(), reason.c_str());
    } else if (disarmed) {
        RCLCPP_INFO(node_->get_logger(), "[%s][State] Disarmed (reason %s)", name_.c_str(), reason.c_str());
    }
    update_landing_state();
}

std::string DroneState::disarm_reason_name(uint8_t reason) {
    // Indexed by Px4DisarmReason (PX4 v1.15.4 arm_disarm_reason_t, src/lib/events/enums.json)
    static const char* names[] = {"TRANSITION_TO_STANDBY", "RC_STICK", "RC_SWITCH", "COMMAND_INTERNAL",
                                  "COMMAND_EXTERNAL", "MISSION_START", "AUTO_DISARM_LAND", "AUTO_DISARM_PREFLIGHT",
                                  "KILL_SWITCH", "LOCKDOWN", "FAILURE_DETECTOR", "SHUTDOWN", "UNIT_TEST",
                                  "RC_BUTTON"};
    return reason < sizeof(names) / sizeof(names[0]) ? names[reason] : "REASON_" + std::to_string(reason);
}

bool DroneState::disarmed_in_air() const {
    std::lock_guard<std::mutex> lock(landed_mutex_);
    return disarmed_in_air_;
}

std::string DroneState::last_disarm_reason() const {
    std::lock_guard<std::mutex> lock(landed_mutex_);
    return last_disarm_reason_;
}

void DroneState::on_in_air(bool in_air) {
    {
        std::lock_guard<std::mutex> lock(landed_mutex_);
        in_air_ = in_air;
        in_air_rx_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (in_air) in_air_true_ns_ = in_air_rx_ns_;
    }
    update_landing_state();
}

LandingState DroneState::compute_landing_state(int64_t now_ns) const {
    if (!status_rx_) return LandingState::UNKNOWN;
    if (!status_armed_) return LandingState::LANDED;
    if (in_air_rx_ns_ == 0 || now_ns - in_air_rx_ns_ > LANDED_STATE_STALE_NS) return LandingState::UNKNOWN;
    if (in_air_) return LandingState::AIRBORNE;
    return takeoff_time_us_ == 0 ? LandingState::ON_GROUND : LandingState::LANDED;
}

std::string DroneState::landed_problem_locked(int64_t now_ns) const {
    if (!status_rx_) return "PX4 landed state unknown: no vehicle_status received";
    if (!status_armed_) return "";
    if (in_air_rx_ns_ == 0) return "PX4 landed state unknown: no " + landed_source_ + " received";
    if (now_ns - in_air_rx_ns_ > LANDED_STATE_STALE_NS) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "PX4 landed state unknown: %s stale (%.1f s old)", landed_source_.c_str(),
                      (now_ns - in_air_rx_ns_) / 1e9);
        return buf;
    }
    return "";
}

LandingState DroneState::get_landing_state() const {
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> lock(landed_mutex_);
    return compute_landing_state(now);
}

std::string DroneState::landed_state_problem() const {
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> lock(landed_mutex_);
    return landed_problem_locked(now);
}

void DroneState::update_landing_state() {
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    LandingState next;
    std::string why;
    {
        std::lock_guard<std::mutex> lock(landed_mutex_);
        next = compute_landing_state(now);
        why = landed_problem_locked(now);
    }
    const LandingState prev = current_landing_state_.exchange(next, std::memory_order_relaxed);
    if (next != prev) {
        RCLCPP_INFO(node_->get_logger(), "[%s][State] Landing State changed: %s -> %s%s%s", name_.c_str(),
                    landing_state_enum_to_string(prev).c_str(), landing_state_enum_to_string(next).c_str(),
                    why.empty() ? "" : " (", why.empty() ? "" : (why + ")").c_str());
    }
}

void DroneState::vehicle_global_position_callback(const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg) {
    static constexpr auto relaxed = std::memory_order_relaxed;

    // Global position is only valid when PX4's accuracy estimate is good enough and it is not dead-reckoning.
    // (px4_msgs for PX4 v1.15 has no lat_lon_valid/alt_valid fields; those arrive in v1.16.)
    const bool lat_lon_ok = !msg->dead_reckoning && msg->eph < HORIZONTAL_ACCURACY_THRESHOLD;
    const bool alt_ok = !msg->dead_reckoning && msg->epv < VERTICAL_ACCURACY_THRESHOLD;
    latest_eph_.store(msg->eph, relaxed);
    latest_epv_.store(msg->epv, relaxed);
    latest_dead_reckoning_.store(msg->dead_reckoning, relaxed);

    bool pos_changed = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        pos_changed = std::abs(msg->lat - latest_lat_) > 1e-7 ||
                      std::abs(msg->lon - latest_lon_) > 1e-7 ||
                      std::abs(msg->alt - latest_alt_) > 0.1f;
        lat_lon_valid_ = lat_lon_ok;
        alt_valid_ = alt_ok;
        latest_lat_ = msg->lat;
        latest_lon_ = msg->lon;
        latest_alt_ = msg->alt;
        latest_alt_ellipsoid_ = msg->alt_ellipsoid;
    }

    last_global_pos_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count(), relaxed);

    if (pos_changed) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "[%s][State] Global position updated: lat=%.7f, lon=%.7f, alt=%.1f",
                     name_.c_str(), msg->lat, msg->lon, msg->alt);
    }

    // Update position fix state; log PX4's raw accuracy values with every change so a
    // flapping estimate can be diagnosed from the drone_core log alone.
    const PositionFixState current_fix = msg_to_position_fix_state(*msg);
    const PositionFixState previous_fix = current_pos_fix_state_.exchange(current_fix, relaxed);
    if (previous_fix != current_fix) {
        RCLCPP_INFO(node_->get_logger(),
                    "[%s][State] Position Fix State changed: %s -> %s (eph=%.2f m, epv=%.2f m, dead_reckoning=%s; "
                    "valid needs eph<%.1f, epv<%.1f, no dead reckoning)",
                    name_.c_str(),
                    position_fix_state_enum_to_string(previous_fix).c_str(),
                    position_fix_state_enum_to_string(current_fix).c_str(),
                    msg->eph, msg->epv, msg->dead_reckoning ? "true" : "false",
                    HORIZONTAL_ACCURACY_THRESHOLD, VERTICAL_ACCURACY_THRESHOLD);
    }
}

void DroneState::vehicle_local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
    static constexpr auto relaxed = std::memory_order_relaxed;

    if (msg->xy_global) {
        std::lock_guard<std::mutex> lock(ref_target_mutex_);
        ref_valid_ = true;
        ref_lat_ = msg->ref_lat;
        ref_lon_ = msg->ref_lon;
    }

    bool local_changed = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        local_changed = std::abs(msg->x - latest_local_x_) > 0.01f ||
                        std::abs(msg->y - latest_local_y_) > 0.01f ||
                        std::abs(msg->z - latest_local_z_) > 0.01f ||
                        std::abs(msg->vx - latest_local_vx_) > 0.01f ||
                        std::abs(msg->vy - latest_local_vy_) > 0.01f ||
                        std::abs(msg->vz - latest_local_vz_) > 0.01f;
        xy_valid_ = msg->xy_valid;
        z_valid_ = msg->z_valid;
        v_xy_valid_ = msg->v_xy_valid;
        v_z_valid_ = msg->v_z_valid;
        latest_local_x_ = msg->x;
        latest_local_y_ = msg->y;
        latest_local_z_ = msg->z;
        latest_local_vx_ = msg->vx;
        latest_local_vy_ = msg->vy;
        latest_local_vz_ = msg->vz;
        latest_local_yaw_ = msg->heading;
    }

    // Calculate compass heading from NED heading only when PX4 marks heading good for control
    if (msg->heading_good_for_control && std::isfinite(msg->heading)) {
        float compass_heading_deg = std::fmod(msg->heading * 180.0f / static_cast<float>(M_PI), 360.0f);
        if (compass_heading_deg < 0.0f) {
            compass_heading_deg += 360.0f;
        }
        latest_compass_heading_.store(compass_heading_deg, relaxed);
    } else {
        latest_compass_heading_.store(NAN, relaxed);
    }
    heading_good_for_control_.store(msg->heading_good_for_control, relaxed);

    last_local_pos_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count(), relaxed);

    if (local_changed) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "[%s][State] Local position updated: x=%.2f, y=%.2f, z=%.2f, vx=%.2f, vy=%.2f, vz=%.2f, hdg=%.2f",
                     name_.c_str(), msg->x, msg->y, msg->z, msg->vx, msg->vy, msg->vz, msg->heading);
    }
}

// VehicleAttitude callback removed - using heading from VehicleLocalPosition instead

// --- Getters ---

NavState DroneState::get_nav_state() const {
    return current_nav_state_.load(std::memory_order_relaxed);
}

PositionFixState DroneState::get_position_fix_state() const {
    return current_pos_fix_state_.load(std::memory_order_relaxed);
}

ArmingState DroneState::get_arming_state() const {
    return current_arming_state_.load(std::memory_order_relaxed);
}

std::string DroneState::global_position_problem() const {
    double lat, lon; float alt;
    if (get_latest_global_position(lat, lon, alt)) return "";
    const int64_t last = last_global_pos_ns_.load(std::memory_order_relaxed);
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    char buf[160];
    if (last == 0) return "no vehicle_global_position received";
    if (now - last > GLOBAL_POS_STALE_NS) {
        std::snprintf(buf, sizeof(buf), "vehicle_global_position stale (%.1f s old)", (now - last) / 1e9);
        return buf;
    }
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        if (health_.flags_valid && health_.global_position_invalid)
            return "PX4 reports global position invalid (failsafe_flags.global_position_invalid)";
    }
    std::snprintf(buf, sizeof(buf), "PX4 accuracy too low: eph=%.2f m (max %.1f), epv=%.2f m (max %.1f), dead_reckoning=%s",
                  latest_eph_.load(std::memory_order_relaxed), HORIZONTAL_ACCURACY_THRESHOLD,
                  latest_epv_.load(std::memory_order_relaxed), VERTICAL_ACCURACY_THRESHOLD,
                  latest_dead_reckoning_.load(std::memory_order_relaxed) ? "true" : "false");
    return buf;
}

bool DroneState::get_latest_global_position(double& lat, double& lon, float& alt) const {
    bool valid = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lat = latest_lat_;
        lon = latest_lon_;
        alt = latest_alt_;
        valid = lat_lon_valid_ && alt_valid_;
    }
    // Stale data is invalid: PX4 stops publishing vehicle_global_position when it loses the estimate.
    const int64_t last = last_global_pos_ns_.load(std::memory_order_relaxed);
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (last == 0 || now - last > GLOBAL_POS_STALE_NS) {
        return false;
    }
    // PX4's own verdict (FailsafeFlags.msg:31) when available, plus our accuracy gate
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        if (health_.flags_valid && health_.global_position_invalid) return false;
    }
    return valid;
}

float DroneState::get_latest_altitude_ellipsoid() const {
    double lat = 0.0, lon = 0.0;
    float alt = 0.0f;
    if (!get_latest_global_position(lat, lon, alt)) {
        return NAN;
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    return std::isfinite(latest_alt_ellipsoid_) ? latest_alt_ellipsoid_ : NAN;
}

void DroneState::set_traffic_state(const std::string& state) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    traffic_state_ = state;
}

std::string DroneState::get_traffic_state() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return traffic_state_;
}

bool DroneState::is_local_position_stale() const {
    const int64_t last = last_local_pos_ns_.load(std::memory_order_relaxed);
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    return last == 0 || now - last > LOCAL_POS_STALE_NS;
}

bool DroneState::get_latest_local_position(float& x, float& y, float& z) const {
    bool valid = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        x = latest_local_x_;
        y = latest_local_y_;
        z = latest_local_z_;
        valid = xy_valid_ && z_valid_;
    }
    // Stale data is invalid (no VehicleLocalPosition for more than LOCAL_POS_STALE_NS).
    const int64_t last = last_local_pos_ns_.load(std::memory_order_relaxed);
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (last == 0 || now - last > LOCAL_POS_STALE_NS) {
        return false;
    }
    // Valid = fresh, EKF xy/z valid, and PX4 does not flag local position invalid (FailsafeFlags.msg:28)
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        if (health_.flags_valid && health_.local_position_invalid) return false;
    }
    return valid;
}

bool DroneState::get_latest_local_velocity(float& vx, float& vy, float& vz) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    vx = latest_local_vx_;
    vy = latest_local_vy_;
    vz = latest_local_vz_;
    return v_xy_valid_ && v_z_valid_;
}

// --- Added: Yaw Getter ---
/**
 * @brief Get the latest received local heading (yaw).
 * Assumes heading is valid if xy position is valid.
 * @return The latest yaw angle in radians (North=0, East=PI/2). Returns NAN if not available/valid.
 */
float DroneState::get_latest_local_yaw() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return xy_valid_ ? latest_local_yaw_ : NAN;
}

/**
 * @brief Get the latest compass heading.
 * @return The latest compass heading in degrees (0-360, 0=North). Returns NAN if not available/valid.
 */
float DroneState::get_latest_compass_heading() const {
    if (is_local_position_stale() || !heading_good_for_control_.load(std::memory_order_relaxed)) {
        return NAN;
    }
    const float hdg = latest_compass_heading_.load(std::memory_order_relaxed);
    return std::isfinite(hdg) ? hdg : NAN;
}
// --- End Added Yaw/Compass Getters ---

// --- Private Helper Functions (State Conversion) ---
// (Implementations copied from drone_controller.cpp)

NavState DroneState::uint8_t_to_nav_state(uint8_t px4_state) const {
    switch (px4_state) {
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MANUAL: return NavState::MANUAL;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ALTCTL: return NavState::ALTCTL;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL: return NavState::POSCTL;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION: return NavState::AUTO_MISSION;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER: return NavState::AUTO_LOITER;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL: return NavState::AUTO_RTL;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSITION_SLOW: return NavState::POSITION_SLOW;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ACRO: return NavState::ACRO;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_DESCEND: return NavState::AUTO_DESCEND;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_TERMINATION: return NavState::TERMINATION;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD: return NavState::OFFBOARD;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_STAB: return NavState::STAB;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF: return NavState::AUTO_TAKEOFF;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND: return NavState::AUTO_LAND;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_FOLLOW_TARGET: return NavState::AUTO_FOLLOW_TARGET;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_PRECLAND: return NavState::AUTO_PRECLAND;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT: return NavState::ORBIT;
        case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF: return NavState::AUTO_VTOL_TAKEOFF;
        default:
            return is_external_nav_state(px4_state) ? NavState::EXTERNAL : NavState::UNKNOWN;
    }
}

std::string DroneState::nav_state_name(uint8_t raw) const {
    if (is_external_nav_state(raw)) {
        const uint8_t patrol = patrol_nav_state_.load();
        return (patrol != 0 && raw == patrol) ? "PATROL" : "EXTERNAL" + std::to_string(raw - 22);
    }
    return nav_state_enum_to_string(uint8_t_to_nav_state(raw));
}


PositionFixState DroneState::msg_to_position_fix_state(const px4_msgs::msg::VehicleGlobalPosition& msg) {
    const bool lat_lon_ok = !msg.dead_reckoning && msg.eph < HORIZONTAL_ACCURACY_THRESHOLD;
    const bool alt_ok = !msg.dead_reckoning && msg.epv < VERTICAL_ACCURACY_THRESHOLD;
    if (lat_lon_ok && alt_ok) return PositionFixState::BOTH_VALID;
    if (lat_lon_ok) return PositionFixState::LAT_LON_VALID;
    if (alt_ok) return PositionFixState::ALT_VALID;
    return PositionFixState::NO_FIX;
}

ArmingState DroneState::uint8_t_to_arming_state(uint8_t px4_arming_state) {
    switch (px4_arming_state) {
        case px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED: return ArmingState::DISARMED;
        case px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED: return ArmingState::ARMED;
        default: return ArmingState::UNKNOWN;
    }
}

// Additional telemetry callbacks
void DroneState::battery_status_callback(const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(battery_mutex_);

    battery_data_.voltage = msg->voltage_v;
    battery_data_.current = msg->current_a;
    battery_data_.remaining = msg->remaining;
    battery_data_.time_remaining = msg->time_remaining_s;
    battery_data_.temperature = msg->temperature;

    // Convert warning level
    switch (msg->warning) {
        case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_NONE:
            battery_data_.warning = "NONE";
            break;
        case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_LOW:
            battery_data_.warning = "LOW";
            break;
        case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_CRITICAL:
            battery_data_.warning = "CRITICAL";
            break;
        case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_EMERGENCY:
            battery_data_.warning = "EMERGENCY";
            break;
        default:
            battery_data_.warning = "UNKNOWN";
    }

    battery_data_.valid = true;
    battery_data_.timestamp = node_->get_clock()->now();
}

void DroneState::sensor_gps_callback(const px4_msgs::msg::SensorGps::SharedPtr msg) {
    auto clean = [](float v) { return std::isfinite(v) ? v : 0.0f; };
    std::lock_guard<std::mutex> lock(gps_mutex_);

    const std::string prev_fix = gps_data_.fix_type;
    gps_data_.fix_type = sensor_gps_fix_type_to_string(msg->fix_type);
    gps_data_.satellites_used = msg->satellites_used;
    gps_data_.hdop = clean(msg->hdop);
    gps_data_.vdop = clean(msg->vdop);
    gps_data_.accuracy_horizontal = clean(msg->eph);
    gps_data_.accuracy_vertical = clean(msg->epv);
    // SensorGps.msg:32-42: JAMMING_STATE_WARNING=2, CRITICAL=3; SPOOFING_STATE_INDICATED=2, MULTIPLE=3
    gps_data_.jamming_detected = (msg->jamming_state >= px4_msgs::msg::SensorGps::JAMMING_STATE_WARNING);
    gps_data_.spoofing_detected = (msg->spoofing_state >= px4_msgs::msg::SensorGps::SPOOFING_STATE_INDICATED);

    gps_data_.valid = true;
    gps_data_.rx_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    gps_data_.timestamp = node_->get_clock()->now();

    if (gps_data_.fix_type != prev_fix) {
        RCLCPP_INFO(node_->get_logger(),
                    "[%s][State] GPS fix changed: %s -> %s (sats=%u, eph=%.2f m, epv=%.2f m, hdop=%.2f, vdop=%.2f)",
                    name_.c_str(), prev_fix.c_str(), gps_data_.fix_type.c_str(),
                    static_cast<unsigned>(gps_data_.satellites_used),
                    gps_data_.accuracy_horizontal, gps_data_.accuracy_vertical,
                    gps_data_.hdop, gps_data_.vdop);
    }
}

void DroneState::failsafe_flags_callback(const px4_msgs::msg::FailsafeFlags::SharedPtr msg) {
    double rc_mode = -1.0;
    const bool rc_mode_known = px4_param("COM_RC_IN_MODE", rc_mode);
    const bool manual_lost = msg->manual_control_signal_lost && !(rc_mode_known && rc_mode == 4.0);

    // Active PX4 failsafe conditions, named after FailsafeFlags.msg fields (px4_msgs release/1.15 lines 25-57).
    // Filtered: manual_control_signal_lost only when live COM_RC_IN_MODE is 4 (stick input disabled: PX4 then always
    // sets it and its failsafe ignores it, ManualControlSelector.cpp:73-86, failsafe.cpp:429-431);
    // auto_mission_missing (we do not use PX4 Mission mode); offboard_control_signal_lost outside OFFBOARD.
    std::vector<std::string> reasons;
    auto add = [&reasons](bool on, const char* name) { if (on) reasons.emplace_back(name); };
    add(msg->angular_velocity_invalid, "angular_velocity_invalid");
    add(msg->attitude_invalid, "attitude_invalid");
    add(msg->local_altitude_invalid, "local_altitude_invalid");
    add(msg->local_position_invalid, "local_position_invalid");
    add(msg->local_position_invalid_relaxed, "local_position_invalid_relaxed");
    add(msg->local_velocity_invalid, "local_velocity_invalid");
    add(msg->global_position_invalid, "global_position_invalid");
    add(msg->offboard_control_signal_lost && get_nav_state() == NavState::OFFBOARD, "offboard_control_signal_lost");
    add(msg->home_position_invalid, "home_position_invalid");
    add(manual_lost, "manual_control_signal_lost");
    add(msg->gcs_connection_lost, "gcs_connection_lost");
    add(msg->battery_warning != 0, "battery_warning");
    add(msg->battery_low_remaining_time, "battery_low_remaining_time");
    add(msg->battery_unhealthy, "battery_unhealthy");
    add(msg->geofence_breached, "geofence_breached");
    add(msg->mission_failure, "mission_failure");
    add(msg->wind_limit_exceeded, "wind_limit_exceeded");
    add(msg->flight_time_limit_exceeded, "flight_time_limit_exceeded");
    add(msg->local_position_accuracy_low, "local_position_accuracy_low");
    add(msg->fd_critical_failure, "fd_critical_failure");
    add(msg->fd_esc_arming_failure, "fd_esc_arming_failure");
    add(msg->fd_imbalanced_prop, "fd_imbalanced_prop");
    add(msg->fd_motor_failure, "fd_motor_failure");
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        health_.flags_valid = true;
        health_.failsafe_reasons = reasons;
        health_.local_position_invalid = msg->local_position_invalid;
        health_.global_position_invalid = msg->global_position_invalid;
        health_.home_position_invalid = msg->home_position_invalid;
        health_.battery_low_remaining_time = msg->battery_low_remaining_time;
        health_.battery_warning = msg->battery_warning;
    }

    std::lock_guard<std::mutex> lock(failsafe_mutex_);
    failsafe_data_.manual_control_lost = manual_lost;
    failsafe_data_.gcs_connection_lost = msg->gcs_connection_lost;
    failsafe_data_.geofence_breached = msg->geofence_breached;
    failsafe_data_.battery_warning = msg->battery_warning;
    failsafe_data_.battery_unhealthy = msg->battery_unhealthy;
    failsafe_data_.wind_limit_exceeded = msg->wind_limit_exceeded;
    failsafe_data_.flight_time_limit_exceeded = msg->flight_time_limit_exceeded;

    // Health score (0-100) over the checks below
    int issues = 0;
    const int total_checks = 8;
    if (manual_lost) issues++;
    if (msg->gcs_connection_lost) issues++;
    if (msg->geofence_breached) issues++;
    if (msg->battery_warning) issues++;
    if (msg->battery_unhealthy) issues++;
    if (msg->wind_limit_exceeded) issues++;
    if (msg->flight_time_limit_exceeded) issues++;
    if (msg->local_position_invalid || msg->global_position_invalid) issues++;
    failsafe_data_.system_health_score = ((total_checks - issues) * 100) / total_checks;

    failsafe_data_.active_warnings.clear();
    failsafe_data_.critical_failures.clear();
    if (msg->battery_warning) failsafe_data_.active_warnings.push_back("Battery warning");
    if (msg->battery_low_remaining_time) failsafe_data_.active_warnings.push_back("Battery low remaining flight time");
    if (msg->wind_limit_exceeded) failsafe_data_.active_warnings.push_back("Wind limit exceeded");
    if (msg->flight_time_limit_exceeded) failsafe_data_.active_warnings.push_back("Flight time limit exceeded");
    if (msg->local_position_accuracy_low) failsafe_data_.active_warnings.push_back("Position accuracy low");

    if (manual_lost) {
        failsafe_data_.critical_failures.push_back(rc_mode_known ? "Manual control signal lost"
                                                                 : "Manual control signal lost (COM_RC_IN_MODE unknown)");
    }
    if (msg->gcs_connection_lost) failsafe_data_.critical_failures.push_back("GCS connection lost");
    if (msg->geofence_breached) failsafe_data_.critical_failures.push_back("Geofence breached");
    if (msg->battery_unhealthy) failsafe_data_.critical_failures.push_back("Battery unhealthy");
    if (msg->local_position_invalid) failsafe_data_.critical_failures.push_back("Local position invalid");
    if (msg->global_position_invalid) failsafe_data_.critical_failures.push_back("Global position invalid");
    if (msg->fd_critical_failure) failsafe_data_.critical_failures.push_back("Critical failure (attitude/altitude limit)");
    if (msg->fd_motor_failure) failsafe_data_.critical_failures.push_back("Motor failure");

    failsafe_data_.valid = true;
    failsafe_data_.timestamp = node_->get_clock()->now();
}

DroneState::HealthData DroneState::get_health() const {
    std::lock_guard<std::mutex> lock(health_mutex_);
    return health_;
}

void DroneState::home_position_callback(const px4_msgs::msg::HomePosition::SharedPtr msg) {
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    bool moved = false;
    uint32_t prev_count = 0;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        moved = home_rx_ns_ != 0 && msg->update_count != home_update_count_;
        prev_count = home_update_count_;
        home_hpos_ = msg->valid_hpos;
        home_alt_ok_ = msg->valid_alt;
        home_lpos_ = msg->valid_lpos;
        home_flags_ok_ = msg->valid_hpos && msg->valid_alt && msg->valid_lpos;
        home_lat_ = msg->lat;
        home_lon_ = msg->lon;
        home_alt_ = msg->alt;
        home_x_ = msg->x;
        home_y_ = msg->y;
        home_z_ = msg->z;
        home_update_count_ = msg->update_count;
        home_rx_ns_ = now;
    }
    if (moved && get_arming_state() == ArmingState::ARMED) {
        // PX4 re-sets Home on arming and at takeoff (Commander.cpp:2103-2110); it moves the RTL target and the
        // height reference, so record every change made while armed.
        RCLCPP_INFO(node_->get_logger(),
                    "[%s][State] PX4 Home changed while armed (update_count %u -> %u): %.7f, %.7f, %.2f m AMSL, "
                    "local %.2f, %.2f, %.2f", name_.c_str(), prev_count, msg->update_count, msg->lat, msg->lon,
                    msg->alt, msg->x, msg->y, msg->z);
    }
}

DroneState::HomeData DroneState::get_home() const {
    HomeData h;
    bool hpos, alt_ok, lpos;
    int64_t rx;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        h.valid = home_flags_ok_;
        hpos = home_hpos_; alt_ok = home_alt_ok_; lpos = home_lpos_;
        h.lat = home_lat_;
        h.lon = home_lon_;
        h.alt_amsl = home_alt_;
        h.x = home_x_;
        h.y = home_y_;
        h.z = home_z_;
        h.update_count = home_update_count_;
        rx = home_rx_ns_;
    }
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    char buf[128];
    if (rx == 0) {
        h.valid = false;
        h.problem = "no home_position received";
    } else if (now - rx > HOME_STALE_NS) {
        h.valid = false;
        std::snprintf(buf, sizeof(buf), "home_position stale (%.1f s old)", (now - rx) / 1e9);
        h.problem = buf;
    } else if (!h.valid) {
        std::snprintf(buf, sizeof(buf), "PX4 Home not set (valid_hpos=%d, valid_alt=%d, valid_lpos=%d)",
                      hpos, alt_ok, lpos);
        h.problem = buf;
    }
    return h;
}

float DroneState::height_above_home(const HomeData& home) const {
    float x, y, z;
    if (!home.valid || !get_latest_local_position(x, y, z)) return NAN;
    return home.z - z;
}

void DroneState::log_home_transition() {
    const HomeData h = get_home();
    if (static_cast<int>(h.valid) == home_logged_valid_) return;
    home_logged_valid_ = h.valid;
    if (h.valid) {
        RCLCPP_INFO(node_->get_logger(), "[%s][State] PX4 Home valid: %.7f, %.7f, %.2f m AMSL, local %.2f, %.2f, %.2f "
                    "(update_count %u)", name_.c_str(), h.lat, h.lon, h.alt_amsl, h.x, h.y, h.z, h.update_count);
    } else {
        RCLCPP_WARN(node_->get_logger(), "[%s][State] PX4 Home invalid: %s", name_.c_str(), h.problem.c_str());
    }
}

bool DroneState::local_to_global(float north, float east, double& lat, double& lon) const {
    double ref_lat, ref_lon;
    {
        std::lock_guard<std::mutex> lock(ref_target_mutex_);
        if (!ref_valid_) return false;
        ref_lat = ref_lat_ * M_PI / 180.0;
        ref_lon = ref_lon_ * M_PI / 180.0;
    }
    // PX4 MapProjection::reproject (src/lib/geo/geo.cpp:90-110), CONSTANTS_RADIUS_OF_EARTH = 6371000 (geo.h:57)
    constexpr double R = 6371000.0;
    const double x_rad = static_cast<double>(north) / R;
    const double y_rad = static_cast<double>(east) / R;
    const double c = std::sqrt(x_rad * x_rad + y_rad * y_rad);
    if (std::fabs(c) > 0) {
        const double sin_c = std::sin(c), cos_c = std::cos(c);
        const double sin_ref = std::sin(ref_lat), cos_ref = std::cos(ref_lat);
        lat = std::asin(cos_c * sin_ref + (x_rad * sin_c * cos_ref) / c) * 180.0 / M_PI;
        lon = (ref_lon + std::atan2(y_rad * sin_c, c * cos_ref * cos_c - x_rad * sin_ref * sin_c)) * 180.0 / M_PI;
    } else {
        lat = ref_lat * 180.0 / M_PI;
        lon = ref_lon * 180.0 / M_PI;
    }
    return true;
}

DroneState::TargetData DroneState::get_target() const {
    std::lock_guard<std::mutex> lock(ref_target_mutex_);
    return target_;
}

bool DroneState::get_triplet_current(double& lat, double& lon, int64_t& rx_ns) const {
    std::lock_guard<std::mutex> lock(ref_target_mutex_);
    lat = triplet_lat_;
    lon = triplet_lon_;
    rx_ns = triplet_rx_ns_;
    return triplet_rx_ns_ != 0;
}

// Telemetry getters
bool DroneState::get_battery_data(BatteryData& data) const {
    uint8_t flags_level = 0;
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        flags_level = health_.flags_valid ? health_.battery_warning : 0;
    }
    std::lock_guard<std::mutex> lock(battery_mutex_);
    data = battery_data_;
    data.warning = worst_battery_warning(data.warning, flags_level);
    return battery_data_.valid;
}

bool DroneState::get_gps_data(GpsData& data) const {
    static constexpr int64_t kGpsStaleNs = 3000000000LL;  // 3 s (PX4 SensorGps publishes at 5-10 Hz)
    std::lock_guard<std::mutex> lock(gps_mutex_);
    data = gps_data_;
    if (!gps_data_.valid) {
        return false;
    }
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (gps_data_.rx_steady_ns > 0 && now_ns - gps_data_.rx_steady_ns > kGpsStaleNs) {
        data.fix_type = "NONE";
        data.satellites_used = 0;
        data.hdop = NAN;
        data.vdop = NAN;
        data.accuracy_horizontal = NAN;
        data.accuracy_vertical = NAN;
        data.jamming_detected = false;
        data.spoofing_detected = false;
        data.valid = false;
        return false;
    }
    return true;
}

bool DroneState::get_failsafe_data(FailsafeData& data) const {
    std::lock_guard<std::mutex> lock(failsafe_mutex_);
    data = failsafe_data_;
    return failsafe_data_.valid;
}

bool DroneState::get_telemetry_data(TelemetryData& data) const {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    data = telemetry_data_;
    return telemetry_data_.valid;
}

bool DroneState::get_wind_data(WindData& data) const {
    std::lock_guard<std::mutex> lock(wind_mutex_);
    data = wind_data_;
    return wind_data_.valid;
}

uint32_t DroneState::get_flight_time_elapsed() const {
    std::lock_guard<std::mutex> lock(landed_mutex_);
    if (!status_armed_ || takeoff_time_us_ == 0 || status_timestamp_us_ <= takeoff_time_us_) {
        return 0;
    }
    return static_cast<uint32_t>((status_timestamp_us_ - takeoff_time_us_) / 1000000ULL);
}

uint32_t DroneState::get_flight_time_limit() const {
    double limit_s = 0.0;
    if (!px4_param("COM_FLT_TIME_MAX", limit_s) || !(limit_s > 0.0)) {
        return 0;
    }
    return static_cast<uint32_t>(std::min(limit_s, 4294967295.0));
}

void DroneState::set_px4_param_source(Px4ParamSource source) {
    std::lock_guard<std::mutex> lock(px4_param_mutex_);
    px4_param_source_ = std::move(source);
}

bool DroneState::px4_param(const std::string& name, double& value) const {
    Px4ParamSource source;
    {
        std::lock_guard<std::mutex> lock(px4_param_mutex_);
        source = px4_param_source_;
    }
    return source && source(name, value);
}

void DroneState::publish_state() {
    drone_interfaces::msg::DroneState msg;

    msg.header.stamp = node_->get_clock()->now();
    msg.header.frame_id = "base_link";
    msg.drone_name = name_;

    // Position
    auto finite_or_zero = [](float v) { return std::isfinite(v) ? v : 0.0f; };
    float x, y, z;
    msg.position_valid = get_latest_local_position(x, y, z);
    msg.local_x = finite_or_zero(x);
    msg.local_y = finite_or_zero(y);
    msg.local_z = finite_or_zero(z);
    msg.local_yaw = finite_or_zero(get_latest_local_yaw());
    const float compass_hdg = get_latest_compass_heading();
    msg.compass_heading_valid = std::isfinite(compass_hdg);
    msg.compass_heading = finite_or_zero(compass_hdg);

    // Velocity
    float vx, vy, vz;
    msg.velocity_valid = get_latest_local_velocity(vx, vy, vz);
    msg.velocity_x = finite_or_zero(vx);
    msg.velocity_y = finite_or_zero(vy);
    msg.velocity_z = finite_or_zero(vz);

    // State
    msg.nav_state = raw_nav_state_.load() == 255 ? nav_state_enum_to_string(get_nav_state()) : nav_state_name(raw_nav_state_.load());
    msg.arming_state = arming_state_enum_to_string(get_arming_state());
    update_landing_state();
    msg.landing_state = landing_state_enum_to_string(get_landing_state());
    msg.landed_state_valid = msg.landing_state != "UNKNOWN";
    msg.landed_source = landed_source_;
    msg.disarmed_in_air = disarmed_in_air();
    msg.last_disarm_reason = last_disarm_reason();

    // Global position
    double lat, lon;
    float alt;
    msg.global_position_valid = get_latest_global_position(lat, lon, alt);
    msg.latitude = lat;
    msg.longitude = lon;
    msg.altitude = alt;
    msg.altitude_ellipsoid = msg.global_position_valid ? get_latest_altitude_ellipsoid() : NAN;
    msg.traffic_state = get_traffic_state();

    // Battery
    BatteryData battery;
    if (get_battery_data(battery)) {
        msg.battery_voltage = battery.voltage;
        msg.battery_current = battery.current;
        msg.battery_remaining = battery.remaining;
        msg.battery_time_remaining = battery.time_remaining;
        msg.battery_temperature = battery.temperature;
        msg.battery_warning = battery.warning;
        msg.battery_valid = battery.valid;
    } else {
        msg.battery_valid = false;
        msg.battery_warning = "UNKNOWN";
    }

    // GPS (always populate so fix_type is UNKNOWN before first sample and NONE on loss/staleness, never empty)
    GpsData gps;
    (void)get_gps_data(gps);
    msg.gps_fix_type = gps.fix_type;
    msg.gps_satellites_used = gps.satellites_used;
    msg.gps_hdop = gps.hdop;
    msg.gps_vdop = gps.vdop;
    msg.gps_accuracy_horizontal = gps.accuracy_horizontal;
    msg.gps_accuracy_vertical = gps.accuracy_vertical;
    msg.gps_jamming_detected = gps.jamming_detected;
    msg.gps_spoofing_detected = gps.spoofing_detected;

    // Failsafe
    FailsafeData failsafe;
    if (get_failsafe_data(failsafe)) {
        msg.system_health_score = failsafe.system_health_score;
        msg.active_warnings = failsafe.active_warnings;
        msg.critical_failures = failsafe.critical_failures;
        msg.can_arm = false;  // set from vehicle_status.pre_flight_checks_pass below
        msg.manual_control_lost = failsafe.manual_control_lost;
        msg.gcs_connection_lost = failsafe.gcs_connection_lost;
        msg.geofence_breached = failsafe.geofence_breached;
        msg.geofence_status = failsafe.geofence_breached ? "OUTSIDE" : "INSIDE";
    } else {
        msg.system_health_score = 0.0f;
        msg.can_arm = false;
        msg.geofence_status = "UNKNOWN";
    }

    // PX4-native health
    const HealthData h = get_health();
    msg.can_arm = h.status_valid && h.pre_flight_checks_pass;  // VehicleStatus.msg:138
    msg.failsafe = h.failsafe;
    msg.failsafe_reasons = h.failsafe_reasons;
    msg.nav_state_user_intention = h.nav_state_user_intention;
    msg.battery_low_remaining_time = h.battery_low_remaining_time;
    msg.home_position_valid = h.flags_valid && !h.home_position_invalid;
    log_home_transition();
    const HomeData home = get_home();
    msg.home_valid = home.valid;
    msg.home_lat = home.lat;
    msg.home_lon = home.lon;
    msg.home_alt_amsl = home.alt_amsl;
    msg.home_x = home.x;
    msg.home_y = home.y;
    msg.home_z = home.z;
    msg.home_update_count = home.update_count;
    msg.height_above_home = height_above_home(home);
    const AttitudeHealth ah = get_attitude_health();
    msg.roll_deg = ah.roll_deg;
    msg.pitch_deg = ah.pitch_deg;
    msg.position_trusted = ah.position_trusted;
    msg.estimator_warnings = ah.estimator_warnings;
    // rc_signal_*, telemetry_link_quality, packet_loss_rate, wind_*: not bridged on PX4 v1.15.4, left 0 (deprecated)

    // Flight time
    msg.altitude_rate = finite_or_zero(vz);
    msg.flight_time_elapsed = get_flight_time_elapsed();
    msg.flight_time_limit = get_flight_time_limit();

    const TargetData tg = get_target();
    msg.target_valid = tg.target_valid;
    msg.target_lat = tg.target_lat;
    msg.target_lon = tg.target_lon;
    msg.target_alt = tg.target_alt;
    msg.target_type = tg.target_type;
    msg.target_loiter_radius = tg.target_loiter_radius;
    msg.next_valid = tg.next_valid;
    msg.next_lat = tg.next_lat;
    msg.next_lon = tg.next_lon;
    state_pub_->publish(msg);
}


// ---------------------------------------------------------------------------------------------------------------
// attitude + EKF position health
// ---------------------------------------------------------------------------------------------------------------
void DroneState::vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
    // VehicleAttitude.msg: q = rotation FRD body -> NED, Hamilton [w, x, y, z]. ZYX Euler (as matrix::Eulerf).
    const float w = msg->q[0], x = msg->q[1], y = msg->q[2], z = msg->q[3];
    if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return;
    }
    constexpr float kRadToDeg = 57.29577951f;
    const float roll = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    const float pitch = std::asin(std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
    std::lock_guard<std::mutex> lock(att_mutex_);
    roll_deg_ = roll * kRadToDeg;
    pitch_deg_ = pitch * kRadToDeg;
}

void DroneState::estimator_flags_callback(const px4_msgs::msg::EstimatorStatusFlags::SharedPtr m) {
    // Field lines: px4_msgs release/1.15 msg/EstimatorStatusFlags.msg
    std::vector<std::string> w;
    const bool dead_reckoning = m->cs_inertial_dead_reckoning || m->cs_wind_dead_reckoning;           // :36, :37
    const bool aiding = m->cs_gps || m->cs_ev_pos || m->cs_opt_flow || m->cs_aux_gpos;              // :9, :19, :10, :45
    const bool gps_rejected = m->cs_gps && (m->reject_hor_pos || m->reject_hor_vel);               // :67, :65
    if (dead_reckoning) w.push_back("dead_reckoning");
    if (!aiding && !m->cs_fake_pos) w.push_back("no_position_aiding");
    if (gps_rejected) w.push_back("gps_glitch");
    if (m->reject_ver_pos) w.push_back("height_rejected");                                           // :68
    if (!m->cs_tilt_align) w.push_back("tilt_not_aligned");                                          // :7
    if (!m->cs_yaw_align) w.push_back("yaw_not_aligned");                                            // :8
    if (m->reject_yaw) w.push_back("heading_rejected");                                              // :69
    if (m->cs_mag_fault) w.push_back("mag_fault");                                                   // :25
    if (m->cs_mag_field_disturbed) w.push_back("mag_interference");                                  // :23
    if (m->fs_bad_mag_x || m->fs_bad_mag_y || m->fs_bad_mag_z || m->fs_bad_hdg || m->fs_bad_mag_decl)
        w.push_back("mag_fusion_error");                                                             // :49-53
    if (m->fs_bad_acc_clipping) w.push_back("accel_clipping");                                       // :60
    if (m->fs_bad_acc_bias) w.push_back("accel_bias");                                               // :58
    if (m->fs_bad_acc_vertical) w.push_back("accel_vertical_bad");                                   // :59
    if (m->cs_gps_yaw_fault) w.push_back("gps_yaw_fault");                                           // :34
    if (m->cs_rng_fault) w.push_back("rangefinder_fault");                                           // :35
    const bool ok = m->cs_tilt_align && m->cs_yaw_align && aiding && !m->cs_fake_pos && !dead_reckoning &&
                    !m->reject_hor_pos;
    {
        std::lock_guard<std::mutex> lock(att_mutex_);
        est_flags_valid_ = true;
        est_position_ok_ = ok;
        est_warnings_ = std::move(w);
        est_rx_ = std::chrono::steady_clock::now();
    }
    if (landed_source_ == "estimator_status_flags") {
        on_in_air(m->cs_in_air);                                                                     // :14
    }
}

DroneState::AttitudeHealth DroneState::get_attitude_health() const {
    AttitudeHealth a;
    const HealthData h = get_health();   // health_mutex_ taken and released before att_mutex_
    std::lock_guard<std::mutex> lock(att_mutex_);
    a.roll_deg = roll_deg_;
    a.pitch_deg = pitch_deg_;
    // EKF2 publishes the flags at >= 1 Hz (EKF2.cpp:1851-1852); 3 s without them = stale
    const bool fresh = est_flags_valid_ &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - est_rx_).count() < 3.0;
    a.estimator_warnings = est_warnings_;
    if (!fresh) {
        a.estimator_warnings.push_back("estimator_stale");
    }
    // Commander's own verdict (failsafe_flags.global/local_position_invalid) also vetoes trust
    const bool commander_ok = !h.flags_valid || (!h.local_position_invalid && !h.global_position_invalid);
    a.position_trusted = fresh && est_position_ok_ && commander_ok;
    return a;
}
