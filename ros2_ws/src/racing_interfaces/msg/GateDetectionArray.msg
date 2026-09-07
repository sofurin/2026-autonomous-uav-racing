# One completed detector pass over a spatially explicit region of a depth
# frame. Processing failures emit no array; source_frame_index gaps and node
# diagnostics expose missing/failed/rate-limited input frames.

uint8 STATUS_OK=0
uint8 STATUS_FLAG_INSUFFICIENT_DEPTH=1
uint8 STATUS_FLAG_REJECTED_CANDIDATE=2

# Independent bit constants. Do not derive them from GateDetection.shape.
uint8 EVALUATED_RECTANGLE=1
uint8 EVALUATED_CIRCLE=2

std_msgs/Header header

# Monotonic callback counter for this producer instance (wraparound permitted).
uint32 source_frame_index
uint32 source_image_width
uint32 source_image_height

# Exact source-image region evaluated by this pass. For a full-frame pass it is
# (0, 0, source_image_width, source_image_height).
sensor_msgs/RegionOfInterest roi
bool is_full_frame

# Fraction of detector-sampled ROI pixels whose depth lies inside the configured
# detector range.
# STATUS_FLAG_INSUFFICIENT_DEPTH means an empty batch is not negative gate
# evidence. Status flags may be combined.
float32 valid_depth_fraction
uint8 status_flags

# A bit is set only when that shape detector completed for this pass. Every
# emitted known shape must have its corresponding bit set.
uint8 evaluated_shape_mask

# The producer caps each batch at 32 accepted hypotheses. When true, detections
# is incomplete and an empty/non-matching remainder must not be inferred.
# Non-finite or invariant-violating candidates are dropped and counted; their
# presence also sets STATUS_FLAG_REJECTED_CANDIDATE.
uint32 rejected_detection_count
bool is_truncated
racing_interfaces/GateDetection[<=32] detections
