# One landing pad: PX4 Home or one of the rally points PX4 RTL can land at (geofence_loader, /<drone>/landing_pads).
string id                         # "home" or "rally-<k>" (k = index in the uploaded rally list, from 1)
string name                       # operator's name for the spot ("Home" for Home)
bool is_home
float64 lat                       # deg WGS84
float64 lon                       # deg WGS84
float32 alt_m                     # pad ground height relative to Home ground, m (as PX4 RTL uses it: rtl.cpp:504-510)
float32 north_m                   # m north of PX4 Home (at the time of publishing)
float32 east_m                    # m east of PX4 Home
