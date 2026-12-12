# Cooperative air-traffic report for one aircraft, with explicit altitude datums and true course.
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_NETWORK_FEED=1       # fleet API feed (internet or ground receiver)
uint8 SOURCE_ONBOARD_RECEIVER=2   # ADSB_VEHICLE from PX4 that DroneOS did not send
uint8 SOURCE_INJECTED=3           # test injection (simulation / bench), never from a live feed

std_msgs/Header header            # stamp = time the position applies to (after dead reckoning)
uint32 icao_address               # 24-bit ICAO address
string callsign                   # "" if unknown
uint8 source
string feed_name                  # "adsb.lol", "readsb", "inject", "onboard"
float64 lat                       # deg WGS84
float64 lon                       # deg WGS84
# Unknown values are never NaN (rosbridge clients can't parse NaN): each value has a *_valid flag and is 0 when
# the flag is false. Readers treat !*_valid as unknown, never as 0.
float32 alt_pressure_m            # pressure altitude, ISA 1013.25 hPa (ADS-B alt_baro)
bool alt_pressure_valid
float32 alt_hae_m                 # height above WGS84 ellipsoid (ADS-B alt_geom)
bool alt_hae_valid
float32 course_deg                # true course over ground, 0..360, 0 = north
bool course_valid
float32 ground_speed_mps
bool ground_speed_valid
float32 vertical_rate_mps         # up positive
bool vertical_rate_valid
float32 baro_rate_mps             # barometric vertical rate, up positive
bool baro_rate_valid
float32 geom_rate_mps             # geometric vertical rate, up positive
bool geom_rate_valid
float32 position_age_s            # age of the underlying position report at header.stamp
bool extrapolated                 # position dead-reckoned from an older report
uint8 emitter_type                # MAVLink ADSB_EMITTER_TYPE
uint16 squawk
bool squawk_valid
