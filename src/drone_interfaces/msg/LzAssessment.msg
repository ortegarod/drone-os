# lz_assessor -> drone_landing: is anyone on a landing pad. One message per pad per detector frame (and at 1 Hz
# without frames, so a dead detector shows as UNKNOWN). Published on /<drone>/lz_assessment.
# Occupied = a confirmed person or vehicle within radius_m of the pad now or in the last 10 s, projected onto the
# pad's own ground height. UNKNOWN when there is no fresh detector output: never read as clear.
uint8 OCCUPIED_UNKNOWN = 0
uint8 OCCUPIED_NO = 1
uint8 OCCUPIED_YES = 2

builtin_interfaces/Time stamp
string drone
string pad_id                     # LandingPad.id
uint8 occupied                    # OCCUPIED_*
string[] occupant_labels          # person / vehicle, one per occupant
float32[] occupant_distances_m    # m from the pad centre, same order
bool frame_saw_spot               # the pad centre was inside the camera footprint in the latest frame
float32 age_s                     # age of the latest detector frame used, s; NaN = no detector output
float32 radius_m                  # occupancy radius around the pad centre
float32 height_above_pad_m        # drone height above this pad's ground at that frame; NaN = unknown
