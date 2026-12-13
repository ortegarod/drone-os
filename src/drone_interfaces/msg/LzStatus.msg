# drone_landing -> drone_core / fleet_api: the onboard landing-spot check (LZ_CHECK external mode).
# Published on /<drone>/lz_status at 2 Hz and on every change.
builtin_interfaces/Time stamp
string drone
bool registered                   # LZ_CHECK registered with PX4 and in force (false while PX4 has dropped it)
string registration_problem       # "" or why LZ_CHECK is not in force, e.g. "PX4 dropped the LZ_CHECK mode (unregistered or unresponsive)"
uint8 nav_state                   # PX4 nav_state of LZ_CHECK (EXTERNAL1..8 = 23..30); 0 if not registered
bool daa_check_registered         # this node's DAA arming check (the second one; drone_patrol has the first) is in force
string daa_check_problem          # "" or why it is not, e.g. "PX4 dropped the DAA_LANDING DAA arming check; registering it again"
bool pads_valid                   # landing pads received from the onboard fence loader
string state                      # IDLE / STANDOFF / LOOK / RETURN / DIVERT / HOLDING / LANDING
string pad_id                     # pad being checked or flown to; "" when idle
string pad_name
string outcome                    # "" / clear / occupied / not_checked / forced / cancelled / stood_down
string message                    # latest event, plain English
string[] occupants                # e.g. "person 4.2 m" at the pad that was found occupied
string[] tried_pads               # pad ids found occupied in this check
float32 look_height_m             # look height above the pad's ground, m; NaN before the look
uint32 event_seq                  # +1 on every new event (alert) since the node started
bool alert                        # the latest event needs the pilot (occupied, holding, not checked)
# What the onboard assessment sees right now, also while no check runs (the pilot's land advice uses it):
string[] occupied_pads            # LandingPad.id of every pad with a fresh OCCUPIED_YES assessment
string[] occupied_text            # same order, e.g. "Home: person 4.2 m"
bool detector_ok                  # fresh (<= 3 s) assessments are arriving
