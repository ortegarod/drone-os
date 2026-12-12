# Batch of air-traffic reports (fleet API -> drone on /<drone>/traffic/feed,
# and onboard receiver -> fleet API on /<drone>/traffic/onboard).
std_msgs/Header header
string source
bool feed_ok
bool px4_feed_ok                  # true when PX4 MAVLink link has delivered packets within 3 s (onboard publisher)
float32 feed_age_s                # age of the newest report in the feed, s; 0 when !feed_age_valid (never NaN)
bool feed_age_valid               # false: age unknown (e.g. no report yet), not 0 s
bool bvlos_mode                   # true when BVLOS mode is enabled on the ground gate
TrafficReport[] aircraft
