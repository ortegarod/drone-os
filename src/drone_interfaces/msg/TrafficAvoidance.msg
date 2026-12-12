# Onboard traffic avoidance decision and command outcome (/<drone>/traffic/avoidance).
uint8 PHASE_START=0
uint8 PHASE_ESCALATED=1           # first action refused, next one tried
uint8 PHASE_CLEARED=2             # no warning for clear_s: recovery action taken
uint8 PHASE_ALERT_ONLY=3          # warning or surveillance loss seen with no manoeuvre: reason says why

uint8 ACTION_NONE=0
uint8 ACTION_HOLD=1               # AUTO_LOITER at current altitude
uint8 ACTION_DESCEND_HOLD=2       # DO_CHANGE_ALTITUDE to the floor: stop and descend in place
uint8 ACTION_LAND=3
uint8 ACTION_RTL=4                # recovery (or BVLOS surveillance-lost return)

uint8 RESULT_ACCEPTED=0
uint8 RESULT_REJECTED=1
uint8 RESULT_NO_ACK=2
uint8 RESULT_NOT_SENT=3

std_msgs/Header header
uint32 icao_address
string callsign
uint8 phase
uint8 action
uint8 result
string reason
string prev_nav_state
float32 target_alt_amsl_m         # NaN if not applicable
float32 range_m
float32 rel_alt_m
uint8 alt_datum
