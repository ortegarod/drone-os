# Mission item executed in local NED coordinates.
# Field names follow MAVLink MISSION_ITEM / MISSION_ITEM_INT, which carry local x/y/z in
# latitude/longitude/altitude when frame is local; wire layout is fixed for cloud/drone compatibility.
uint16 command          # 16 (NAV_WAYPOINT), or 20 (RETURN_TO_LAUNCH) / 21 (LAND) only as the last item (position ignored on 20/21)
float64 latitude        # Local North x in meters (finite for command 16; MAVLink MISSION_ITEM local-frame convention)
float64 longitude       # Local East y in meters (finite for command 16; MAVLink MISSION_ITEM local-frame convention)
float32 altitude        # Local Down z in meters NED, negative above the EKF local origin (finite for command 16)
float32 yaw             # Unused; vehicle flies nose along each leg
float32 acceptance_radius # 3D acceptance radius in meters (finite; <= 0 uses default 2.0 m)
float32 hold_time       # Hold duration at waypoint in seconds (finite and >= 0)
bool autocontinue       # Must be true (autocontinue=false is refused at upload)
uint8 frame             # Only 1 (MAV_FRAME_LOCAL_NED) is accepted; global frames are planned for a later release

# Supported MAV_CMD values:
# 16 = MAV_CMD_NAV_WAYPOINT (fly to local NED x/y/z)
# 20 = MAV_CMD_NAV_RETURN_TO_LAUNCH (last item only; position ignored)
# 21 = MAV_CMD_NAV_LAND (last item only; position ignored)
