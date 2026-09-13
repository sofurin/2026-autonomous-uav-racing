# Current per-image conditional obstacle record. No certified physical identity.
uint64 track_id
uint32 support_samples
uint8 shape
# Evidence from this image: bit 1 full detector, bit 2 partial assessment.
uint8 source_mask
bool complete_frame
geometry_msgs/Pose plane_pose
geometry_msgs/Point crossing_target
geometry_msgs/Point[<=32] nominal_region
float64 center_error_m
float64 normal_error_rad
# Negative means unknown, never zero/perfect by omission.
float64 in_plane_error_rad
bool error_region_checked
bool error_region_nonempty
string<=2048 model_key

# Bound to this track and its nominal_region, not to the enclosing current assessment.
racing_interfaces/NominalApertureBudget nominal_budget

# Version 1: complete single-source modeled inner opening, before any body,
# tracking, safety or pose erosion. Same plane_pose/frame/source as this track.
# Opening dimensions remain model assumptions unless separately verified.
# Version 0 requires empty geometry; partial/fused regions cannot be expanded.
uint8 opening_region_version
geometry_msgs/Point[<=32] opening_region

# Preserve complete evidence independently when a partial observation narrows
# the current record. Never expand nominal_region by substituting this source.
racing_interfaces/FullPassageSource full_source

# Original observation time/frame for this gate. Empty means enclosing source
# for older synthetic callers. A historical future gate never borrows current time.
std_msgs/Header observation_header
