# Complete drone state message for rosbridge integration
std_msgs/Header header
string drone_name

# Position data (NED frame)
float32 local_x
float32 local_y
float32 local_z
float32 local_yaw
float32 compass_heading        # Compass heading in degrees (0-360, 0=North)
bool compass_heading_valid     # True when VehicleLocalPosition.heading_good_for_control and fresh (< 1 s)
bool position_valid

# Velocity data (NED frame)
float32 velocity_x
float32 velocity_y
float32 velocity_z
bool velocity_valid

# State information
string nav_state
string arming_state
string landing_state              # see "Landed state" below

# Global position (GPS)
float64 latitude
float64 longitude
float32 altitude
float32 altitude_ellipsoid        # m above WGS84 ellipsoid (vehicle_global_position.alt_ellipsoid); NaN when invalid
bool global_position_valid

# Battery & Power
float32 battery_voltage
float32 battery_current
float32 battery_remaining
float32 battery_time_remaining
float32 battery_temperature
string battery_warning
bool battery_valid

# GPS detailed info
string gps_fix_type
uint8 gps_satellites_used
float32 gps_hdop
float32 gps_vdop
float32 gps_accuracy_horizontal
float32 gps_accuracy_vertical
bool gps_jamming_detected
bool gps_spoofing_detected

# System health
float32 system_health_score
string[] active_warnings
string[] critical_failures
bool can_arm
bool manual_control_lost
bool gcs_connection_lost
bool geofence_breached

# Communication status
float32 rc_signal_strength
bool rc_signal_valid
float32 telemetry_link_quality
float32 packet_loss_rate

# Flight performance
float32 wind_speed
float32 wind_direction
float32 altitude_rate

# Safety status
string geofence_status
uint32 flight_time_elapsed        # s since PX4 detected takeoff (vehicle_status.takeoff_time); 0 before takeoff / disarmed
uint32 flight_time_limit          # s, live PX4 COM_FLT_TIME_MAX; 0 = no PX4 limit (<= 0) or not reported

# --- PX4-native health/failsafe (added) ---
bool failsafe                     # vehicle_status.failsafe: a PX4 failsafe is active
string[] failsafe_reasons         # active failsafe_flags field names (e.g. geofence_breached)
string nav_state_user_intention   # mode the user selected (differs from nav_state during a failsafe)
bool battery_low_remaining_time   # failsafe_flags.battery_low_remaining_time
bool home_position_valid          # !failsafe_flags.home_position_invalid

# --- Where PX4 is heading (position_setpoint_triplet; valid only in PX4 auto modes, not OFFBOARD) ---
bool target_valid                 # triplet.current.valid
float64 target_lat                # deg
float64 target_lon                # deg
float32 target_alt                # metres AMSL (PositionSetpoint.alt)
string target_type                # POSITION/VELOCITY/LOITER/TAKEOFF/LAND/IDLE
float32 target_loiter_radius      # m
bool next_valid                   # triplet.next.valid
float64 next_lat
float64 next_lon

# --- Attitude (/fmu/out/vehicle_attitude, PX4 v1.18 dds_topics.yaml:65-67; q = FRD body -> NED) ---
float32 roll_deg                  # deg, right wing down positive; NaN until the first sample
float32 pitch_deg                 # deg, nose up positive

# --- Position health (/fmu/out/estimator_status_flags, PX4 v1.18 dds_topics.yaml:29-31, at most 5 Hz) ---
bool position_trusted             # EKF aligned, fusing a horizontal position source (GNSS/EV/flow/aux), not dead-reckoning,
                                  # GNSS not declared faulty, not fake position, flags < 3 s old
string[] estimator_warnings       # short names (PX4 v1.18 EstimatorStatusFlags.msg line):
#   dead_reckoning      cs_inertial_dead_reckoning (:36) or cs_wind_dead_reckoning (:37)
#   no_position_aiding  none of cs_gnss_pos (:9), cs_ev_pos (:19), cs_opt_flow (:10), cs_aux_gpos (:45) while not cs_fake_pos
#   gps_fault           cs_gnss_fault (:52): EKF2 declared the GNSS measurements faulty
#   height_source_fault cs_gnss_hgt_fault (:54) or cs_baro_fault (:50)
#   tilt_not_aligned    !cs_tilt_align (:7)     yaw_not_aligned  !cs_yaw_align (:8)
#   mag_fault           cs_mag_fault (:25)      mag_interference cs_mag_field_disturbed (:23)
#   mag_fusion_error    fs_bad_mag_x/y/z, fs_bad_hdg, fs_bad_mag_decl
#   accel_clipping      fs_bad_acc_clipping     accel_vertical_bad fs_bad_acc_vertical
#   gps_yaw_fault       cs_gnss_yaw_fault (:34)  rangefinder_fault cs_rng_fault (:35)
#   (v1.18 dropped the per-observation innovation rejections reject_* and fs_bad_acc_bias from this message.)
#   estimator_stale     no estimator_status_flags for > 3 s

# --- PX4 Home (<px4_namespace>out/home_position_v1, PX4 v1.18 dds_topics.yaml:103-105; published on change) ---
# The point PX4 RTL, geofence distance/height limits and relative-altitude commands use. Moves with the
# landed, disarmed vehicle. home_position_valid above is PX4's failsafe flag; home_valid is this data.
bool home_valid                   # valid_hpos && valid_alt && valid_lpos
float64 home_lat                  # deg WGS84 (last received; NaN before the first message)
float64 home_lon                  # deg WGS84
float32 home_alt_amsl             # m AMSL
float32 home_x                    # m, local NED north of the EKF origin
float32 home_y                    # m, local NED east of the EKF origin
float32 home_z                    # m, local NED down from the EKF origin
uint32 home_update_count          # PX4 counter; changes when Home moves
float32 height_above_home         # m, up positive = home_z - local_z; NaN when !home_valid or local position invalid

# --- Landed state (PX4 land detector) ---
# landing_state above: UNKNOWN | ON_GROUND | AIRBORNE | LANDED, from the land detector (landed_source):
#   disarmed -> LANDED; armed and in air -> AIRBORNE; armed, on the ground, not yet taken off -> ON_GROUND;
#   armed, on the ground after takeoff (waiting for auto-disarm) -> LANDED; armed with the land detector input
#   missing or > 3 s old -> UNKNOWN; no vehicle_status yet -> UNKNOWN.
bool landed_state_valid           # landing_state != UNKNOWN
string landed_source              # PX4 topic of the landed state: vehicle_land_detected
bool disarmed_in_air              # PX4 disarmed while its land detector said "in air" (or while the landed state was
                                  # unknown, for a kill switch / failsafe disarm); cleared on arm
string last_disarm_reason         # vehicle_status.latest_disarming_reason at the last disarm (e.g. KILL_SWITCH,
                                  # LANDING, COMMAND_EXTERNAL, FAILSAFE); "" until drone_core sees a disarm

# --- Detect-and-avoid episode state (drone_core) ---
string traffic_state              # "", "ALERT", "AVOIDING", "RECOVERING"

# PX4 data freshness. When vehicle_status, failsafe_flags or battery_status stop arriving for more than 1.5 s
# (PX4 sends each at least every 500 ms), the fields taken from them are reported UNKNOWN/invalid, can_arm is false
# and px4_data_problem says which topic is how old (also added to critical_failures). nav_state and arming_state
# keep the last values PX4 reported (so a drone that was flying still counts as armed), not current while this is set.
float32 px4_data_age_s      # seconds since the last vehicle_status; -1 before the first one
string px4_data_problem     # empty while PX4 data is current
