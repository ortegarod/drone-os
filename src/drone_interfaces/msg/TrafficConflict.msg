# Per-aircraft detect-and-avoid conflict assessment in a shared altitude datum.
uint8 TIER_NONE=0
uint8 TIER_ADVISORY=1
uint8 TIER_CAUTION=2
uint8 TIER_WARNING=3

uint8 DATUM_UNKNOWN=0             # aircraft or own altitude missing in every common datum: treated as co-altitude
uint8 DATUM_PRESSURE=1
uint8 DATUM_HAE=2

uint32 icao_address
string callsign
uint8 source
uint8 tier
uint8 alt_datum
float32 range_m                   # horizontal distance now
float32 bearing_deg               # bearing from the drone to the aircraft (0..360, 0 = north)
float32 rel_alt_m                 # aircraft minus drone in alt_datum; NaN if DATUM_UNKNOWN
float32 vertical_rate_mps         # relative vertical rate (aircraft minus drone, up positive; m/s)
float32 range_rate_mps            # horizontal range rate (> 0 opening/receding, < 0 closing); NaN if kinematics_assumed
float32 time_to_loss_of_wc_s      # 0 if already inside; NaN if not within the lookahead
float32 t_cpa_s
float32 hmd_m                     # horizontal miss distance at CPA
float32 vmd_m                     # vertical separation at CPA (NaN if DATUM_UNKNOWN)
float32 position_age_s
bool kinematics_assumed           # course/speed missing: worst case (head-on) used
