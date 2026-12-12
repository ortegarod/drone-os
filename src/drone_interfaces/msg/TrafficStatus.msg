# Onboard detect-and-avoid surveillance and conflict status (4 Hz on /<drone>/traffic/status).
std_msgs/Header header
bool surveillance_ok              # at least one source fresh (feed rx <= 5 s, onboard receiver seen) and own state valid
string surveillance_problem       # "" or plain reason, e.g. "traffic feed 7.2 s old", "own pressure altitude unavailable"
bool px4_feed_ok                  # PX4 MAVLink link heard within 3 s
bool own_pressure_valid
float32 own_alt_pressure_m
bool own_hae_valid
float32 own_alt_hae_m
float32 h_wc_m                    # thresholds actually used (from NAV_TRAFF_A_HOR / A_VER / COLL_T)
float32 v_wc_m
float32 lookahead_s
TrafficConflict[] conflicts       # tier >= ADVISORY, sorted warning first
