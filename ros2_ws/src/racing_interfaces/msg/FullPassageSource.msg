# Unmodified complete detector evidence supporting a current passage record.
# Version 0 is the entirely default/empty message. Version 1 is bound to the
# parent's exact image stamp and world frame; the full producer's sequence may
# differ from the partial producer's sequence. No cross-frame inheritance.
# This reference never replaces the parent's fused nominal_region or its
# uncertainty. Opening dimensions remain assumptions from model_key.
uint8 version
std_msgs/Header header
uint32 source_frame_index
uint8 shape
string<=2048 model_key
geometry_msgs/Pose plane_pose
geometry_msgs/Point crossing_target
geometry_msgs/Point[<=32] nominal_region
geometry_msgs/Point[<=32] opening_region
racing_interfaces/NominalApertureBudget nominal_budget
float64 quality
float64 center_error_m
float64 normal_error_rad
# Negative is explicitly unknown; never convert it to zero when merging.
float64 in_plane_error_rad
bool error_region_checked
bool error_region_nonempty
