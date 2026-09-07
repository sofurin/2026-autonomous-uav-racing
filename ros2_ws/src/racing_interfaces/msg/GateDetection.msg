# A detector-accepted gate hypothesis before mission shape filtering, target
# association, or control selection. Consumers must not infer priority from the
# array index. All geometry is expressed in GateDetectionArray.header.frame_id.

uint8 SHAPE_UNKNOWN=0
uint8 SHAPE_RECTANGLE=1
uint8 SHAPE_CIRCLE=2

# Unknown or future values must be ignored by consumers of this schema version.
# This producer emits only RECTANGLE and CIRCLE.
uint8 shape

# Aperture-center pose. The gate-frame +Z axis is the unit plane normal pointing
# toward the observing depth camera. For rectangles, +X follows the measured
# outer-frame width and +Y follows its height. Circle roll is deterministic but
# has no physical meaning.
geometry_msgs/Pose pose

# Shape-conditioned dimensions in metres. RECTANGLE requires positive outer
# and nominal opening width/height and zero radii. CIRCLE requires positive
# measured ring-centreline and nominal opening radii and zero rectangle
# dimensions. The fitted ring-centreline radius is an independent aperture
# measurement, not an outer-frame radius; no ordering between the two circle
# radii is implied. Nominal opening dimensions come from the approved course
# configuration; they are not inferred from frame thickness.
float32 measured_outer_width_m
float32 measured_outer_height_m
float32 measured_ring_radius_m
float32 nominal_opening_width_m
float32 nominal_opening_height_m
float32 nominal_opening_radius_m

# Orthogonal RMS of the accepted 3-D cluster about its fitted plane, in metres.
float32 plane_rms_m

# Detector and geometry-usability scores in [0, 1]. They are monotonic quality
# scores, not calibrated probabilities and not comparable across shape types.
float32 detection_quality
float32 geometry_confidence

# True for a rectangle recovered from an incomplete frame, or a clipped circle
# continued from a confirmed identity using current opposed arc measurements.
# A partial circle may continue an existing confirmed track, never create one.
bool is_partial
