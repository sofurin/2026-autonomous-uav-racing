# One source image, one shared obstacle history, one conditional MINCO attempt.
# This node is an offline/ground shadow; no output grants flight authority.
std_msgs/Header header
uint32 source_frame_index
uint32 target_epoch
uint64 target_id
uint32 tracked_obstacles
bool shadow_only
bool candidate_only
bool path_clearance_checked
bool crossing_authorized
uint8 STATUS_WAITING=0
uint8 STATUS_CANDIDATE_BUILT=1
uint8 STATUS_MISSING=2
uint8 STATUS_AMBIGUOUS=3
uint8 STATUS_INVALID_INPUT=4
uint8 STATUS_STALE=5
uint8 STATUS_AWAITING_INPUTS=6
uint8 STATUS_AWAITING_ODOMETRY=7
uint8 STATUS_SOLVER_REJECTED=8
uint8 STATUS_DISABLED=9
uint8 status
uint8 global_minco_status
uint64 solver_elapsed_ns
# Only CANDIDATE_BUILT contains geometry/samples. IDs may diagnose cleared state.
UnifiedPassageTrack[<=3] planned_gates
# Exact joined assessment, including its dimension/footprint assumptions.
# A full-only frame legitimately carries STATUS_NO_REGION here.
PartialPassageAssessment source_assessment
geometry_msgs/Point start_position
geometry_msgs/Point terminal_position
float64[<=4] piece_durations_s
string<=160 generator_profile_id
string<=160 representation_profile_id
string<=64 trajectory_content_id_sha256
geometry_msgs/Point[<=129] trajectory_samples

# Version 1 transports the exact global quintic B-spline. Breaks are cumulative
# piece_durations_s. Samples remain visualization only; consumers validate the
# content hash, geometry, dynamics, start seam and mission before execution.
uint8 spline_version
geometry_msgs/Point[<=9] spline_translation_controls
float64[<=15] spline_yaw_controls
