# Diagnostic geometric assessment, NOT flight guidance or crossing permission.
# All supplied physical sizes and error bounds remain configuration assumptions.
# A consumer must not use a nonempty polygon as proof of free space or swept-
# vehicle clearance. The existing GateDetection aperture-centre pose is separate.

uint8 STATUS_DISABLED=0
uint8 STATUS_NO_REGION=1
uint8 STATUS_CONDITIONAL_REGION=2
uint8 STATUS_STALE=3
uint8 STATUS_TARGET_CHANGED=4
uint8 STATUS_INVALID_INPUT=5
uint8 STATUS_AMBIGUOUS=6
uint8 STATUS_MISSION_RESET=7

# For an image result this is the ORIGINAL source image stamp/frame. For an
# invalidation event it is the event's ROS stamp; invalid messages contain no
# polygon and zero target/plane fields. Status must be checked before geometry.
std_msgs/Header header
uint32 source_frame_index
uint32 target_epoch
uint8 status

# Always true for this producer, including when a region is available.
bool assessment_only
string model_profile
float64 assumed_outer_width_m
float64[<=8] assumed_outer_heights_m
float64 assumed_opening_width_m
float64 assumed_opening_height_m
float64 assumed_plane_body_width_m
float64 assumed_plane_body_height_m
float64 assumed_pose_error_m
float64 assumed_tracking_error_m
float64 assumed_safety_margin_m
float64 max_source_age_s

# Number of distinct clusters whose configured assumptions and current visible
# boundary constraints yielded a region. Exactly one is required; no nearest-cluster
# ranking is used to silently resolve multiple candidates.
uint32 region_candidate_count

# Plane origin is the reference model's CONDITIONAL aperture centre, not the
# chosen crossing point. Plane +X is its width axis and +Z faces the camera.
# With both horizontal beams visible, their current inner-edge midpoint anchors
# height; the region is also restricted to their jointly observed horizontal span.
# Polygon and target are expressed directly in header.frame_id, in metres.
# Up to eight rectangular models can create at most 32 intersection vertices.
geometry_msgs/Pose plane_pose
geometry_msgs/Point[<=32] feasible_polygon
geometry_msgs/Point preferred_point
geometry_msgs/Point target_point
