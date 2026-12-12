# geofence_loader -> drone_landing, lz_assessor: the pads PX4 RTL can land at and the flight area PX4 enforces, after
# the fence and rally points were uploaded and read back from PX4. Published on /<drone>/landing_pads
# (RELIABLE + TRANSIENT_LOCAL, latched) after every verified upload or read-back.
builtin_interfaces/Time stamp
string drone
string fence_hash                 # hash of the verified fence payload these pads come from
bool home_valid                   # PX4 answered HOME_POSITION
float64 home_lat                  # deg; PX4 Home when published (consumers use their live Home for N/E)
float64 home_lon
float32 home_alt_amsl             # m
float32 cruise_floor_m            # site's above-tree cruise floor (min_cruise_altitude_m), 0 = none
bool fence_valid                  # false: no flight area onboard (PX4 keeps only its cylinder)
GeoPolygon inclusion              # flight area PX4 enforces
GeoPolygon[] exclusions           # no-fly areas PX4 enforces
float32 max_altitude_m            # flight-area ceiling above Home (GF_MAX_VER_DIST), 0 = unknown
LandingPad[] pads                 # pads[0] = Home, then the rally points in upload order
