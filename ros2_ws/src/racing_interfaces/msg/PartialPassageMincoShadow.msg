# Numerical MINCO attempt from ONE current conditional passage. Never a
# complete GateTrack, controller input, collision certificate or flight permit.
std_msgs/Header header
uint32 source_frame_index
uint32 target_epoch
bool shadow_only
bool candidate_only
bool path_clearance_checked
uint8 STATUS_WAITING=0
uint8 STATUS_CANDIDATE_BUILT=1
uint8 STATUS_REJECTED=2
uint8 STATUS_IDENTITY_CHANGED=3
uint8 STATUS_STALE=4
uint8 STATUS_AWAITING_ODOMETRY=5
uint8 STATUS_SOLVER_REJECTED=6
uint8 STATUS_DISABLED=7
uint8 status
# Same values as GlobalSplineMinimumJerkBuildStatus; 255 means no backend call.
uint8 global_minco_status
uint64 solver_elapsed_ns
uint32 support_samples

# Populated only for CANDIDATE_BUILT; all candidate fields are cleared otherwise.
# Retains the exact camera source, size hypotheses, footprint and error profile.
# The world polygon has NOT been eroded for VIO/extrinsic uncertainty.
PartialPassageAssessment source_assessment
geometry_msgs/Point start_position
geometry_msgs/Point crossing_target
geometry_msgs/Point terminal_position
geometry_msgs/Point[<=32] world_feasible_polygon
float64[<=2] piece_durations_s
string<=160 generator_profile_id
string<=160 representation_profile_id
string<=64 trajectory_content_id_sha256
# Visualization samples including start, crossing knot and terminal. They are
# not a continuous range witness or swept-vehicle clearance check.
geometry_msgs/Point[<=65] trajectory_samples
