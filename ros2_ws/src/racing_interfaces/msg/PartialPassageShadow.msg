# Diagnostic world-frame continuity only. Never a GateTrack, planner target,
# crossing permission, or collision certificate.
uint8 STATUS_WAITING=0
uint8 STATUS_CONSISTENT=1
uint8 STATUS_REJECTED=2
uint8 STATUS_IDENTITY_CHANGED=3
uint8 STATUS_STALE=4
uint8 STATUS_DISABLED=5
uint8 STATUS_AWAITING_ODOMETRY=6
uint8 STATUS_RESET=7

# Original image time in the world frame for a consistent result; event time
# for reset/expiry. All geometry is empty/zero unless status is CONSISTENT.
std_msgs/Header header
uint32 source_frame_index
uint32 target_epoch
uint8 status
uint32 consecutive_samples
bool assessment_only
# Always false in this producer; consistency is not swept-motion clearance.
bool path_clearance_checked
geometry_msgs/Pose plane_pose
geometry_msgs/Point[<=32] feasible_polygon
geometry_msgs/Point target_point
