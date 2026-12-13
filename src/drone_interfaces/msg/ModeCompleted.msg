# Published on /<drone>/mode_completed when PX4 reports a mode finished (/fmu/out/mode_completed,
# PX4 v1.18 msg/versioned/ModeCompleted.msg). Of PX4's own modes only Navigator publishes it, with
# RESULT_SUCCESS, every navigator cycle while finished: Takeoff (takeoff.cpp:180), Land (land.cpp:121),
# Mission (mission_base.cpp:536), VTOL takeoff (vtol_takeoff.cpp:173), and since v1.17 also an RTL that has
# landed (rtl_direct.cpp:121, IDLE after landing). drone_core forwards the first of each burst. Not published
# on user mode switches or failsafes. External (ROS 2) modes report their own completion (e.g. /<drone>/patrol/status).
builtin_interfaces/Time stamp   # drone_core receive time (ROS clock)
string drone                    # e.g. drone1
string mode                     # nav_state name, e.g. AUTO_TAKEOFF, AUTO_RTL, AUTO_LAND
uint8 nav_state                 # raw PX4 nav_state
string result                   # SUCCESS or FAILURE_OTHER (or RESULT_<n>)
uint8 result_code               # raw PX4 result (0 = success, 100 = failure other)
