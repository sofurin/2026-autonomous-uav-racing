# Candidate-only telemetry for one rolling-prefix request-builder and global
# MINCO attempt. This schema is permanently shadow-only: it carries an
# UNCERTIFIED numerical candidate or its failure diagnostics, never a motion
# authorization. Both booleans below MUST be true for every publisher and MUST
# be checked by every receiver. A false value invalidates the whole message.
bool shadow_only
bool candidate_only

# This schema has exactly one candidate state. It is deliberately not an enum
# that can later grow an executable state. Absence of a built candidate is
# represented by builder_status/global_minco_status, not by another authority
# level.
uint8 CANDIDATE_STATE_UNCERTIFIED=0
uint8 candidate_state

# Exact world-frame selector event. header.stamp is the event time and
# header.frame_id is the fixed world frame. exact_event_time_token preserves the
# nonzero opaque sec/nsec identity used by the in-process event envelope; it is
# not a duration, sequence counter, or permission token.
std_msgs/Header header
uint64 exact_event_time_token

# Tracker/snapshot provenance copied without relabeling. All identity/revision
# fields are nonzero for an admitted event. source_frame_index is the detector
# producer's callback index for that exact source frame.
uint64 tracker_source_instance
uint64 world_frame_epoch
uint64 monotonic_clock_epoch
uint64 batch_revision
uint32 source_frame_index

# OrderedFreshGatePrefix metadata. prefix_gate_count is zero when no prefix was
# available and otherwise lies in [1, 3]. Entries [0, prefix_gate_count) are in
# planning order. All unused tail entries MUST be zero. Each logical slot is the
# (leg, slot, course) triple from the same selector result; track IDs are local
# to tracker_source_instance and geometry revisions are exact track revisions.
uint8 prefix_gate_count
uint64[3] prefix_leg_indices
uint64[3] prefix_slot_indices
uint64[3] prefix_course_indices
uint64[3] prefix_source_track_ids
uint64[3] prefix_geometry_revisions

# One-to-one wire values for OrderedFreshGatePrefixStopReason. NOT_AVAILABLE is
# a wire-only sentinel used when no OrderedFreshGatePrefix was available; it is
# not a core stop reason.
uint8 PREFIX_STOP_REASON_CURRENT_LEG_END=0
uint8 PREFIX_STOP_REASON_CAPACITY_REACHED=1
uint8 PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_ABSENT=2
uint8 PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_INELIGIBLE=3
uint8 PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_UNCERTAIN=4
uint8 PREFIX_STOP_REASON_FUTURE_SLOT_AMBIGUOUS=5
uint8 PREFIX_STOP_REASON_CROSS_SLOT_CONFLICT=6
uint8 PREFIX_STOP_REASON_INTERNAL_PLAN_INVARIANT=7
uint8 PREFIX_STOP_REASON_FUTURE_EXACT_TRACK_INCOMPATIBLE=8
uint8 PREFIX_STOP_REASON_FUTURE_SLOT_UNOBSERVED=9
uint8 PREFIX_STOP_REASON_NOT_AVAILABLE=255
uint8 prefix_stop_reason

# first_blocked_* identifies the exact logical slot that stopped prefix growth.
# has_first_blocked_slot is authoritative only for presence of these diagnostic
# coordinates, never for motion. When false, all blocked-slot indices MUST be
# zero. Counts are the selector's saturated diagnostics for that blocked slot;
# they are zero when no prefix or no blocked slot exists.
bool has_first_blocked_slot
uint64 first_blocked_leg_index
uint64 first_blocked_slot_index
uint64 first_blocked_course_index
uint32 possible_candidate_count
uint32 compatible_candidate_count
uint32 cross_slot_conflict_count

# One-to-one wire values for RollingMincoShadowBuildStatus. Even
# UNCERTIFIED_CANDIDATE_BUILT means only that a numerical shadow candidate was
# formed; every value is a diagnostic outcome and grants no motion authority.
uint8 BUILDER_STATUS_UNCERTIFIED_CANDIDATE_BUILT=0
uint8 BUILDER_STATUS_INVALID_PREFIX=1
uint8 BUILDER_STATUS_INVALID_EVENT_TIME_START=2
uint8 BUILDER_STATUS_INVALID_COURSE_HEADING=3
uint8 BUILDER_STATUS_INVALID_POLICY=4
uint8 BUILDER_STATUS_TOTAL_DURATION_LIMIT_EXCEEDED=5
uint8 BUILDER_STATUS_BACKEND_REQUEST_REJECTED=6
uint8 BUILDER_STATUS_RESOURCE_LIMIT=7
uint8 BUILDER_STATUS_MINCO_QUALITY_GATE_REJECTED=8
uint8 BUILDER_STATUS_NUMERICAL_FINALIZATION_FAILURE=9
uint8 BUILDER_STATUS_GLOBAL_ASSEMBLY_FAILED=10
uint8 BUILDER_STATUS_INTERNAL_FAILURE=11
uint8 builder_status

# Project-owned global MINCO generator profile and one-to-one wire values for
# GlobalSplineMinimumJerkBuildStatus. The profile remains populated for an
# attempted backend call even when it fails. NOT_ATTEMPTED is a wire-only
# sentinel and is not a core build-status value.
string<=160 global_minco_profile_id
uint8 GLOBAL_MINCO_STATUS_UNCERTIFIED_CANDIDATE_BUILT=0
uint8 GLOBAL_MINCO_STATUS_INVALID_REQUEST=1
uint8 GLOBAL_MINCO_STATUS_RESOURCE_LIMIT=2
uint8 GLOBAL_MINCO_STATUS_LEGACY_QUALITY_GATE_REJECTED=3
uint8 GLOBAL_MINCO_STATUS_NUMERICAL_FINALIZATION_FAILURE=4
uint8 GLOBAL_MINCO_STATUS_GLOBAL_ASSEMBLY_FAILED=5
uint8 GLOBAL_MINCO_STATUS_NOT_ATTEMPTED=255
uint8 global_minco_status

# Exact represented request durations, in order. On
# UNCERTIFIED_CANDIDATE_BUILT this bounded sequence must contain
# prefix_gate_count + 1 positive values (at most four):
# start-to-first-gate, inter-gate spans, and final-gate-to-stop. It is empty when
# no request was built. These values are candidate inputs, not timing approval.
float64[<=4] piece_durations_s

# Nominal zero-terminal-PVA endpoint in header.frame_id, in metres. It is the
# requested point beyond the final prefix gate. Zero terminal PVA is only a
# polynomial boundary condition; it is not evidence that free space, braking,
# or a physical stop exists. The point is all-zero when no request was built.
geometry_msgs/Point terminal_stop_position_m

# Canonical trajectory identifiers are populated only when the global backend
# built its UNCERTIFIED candidate. The content ID is exactly 64 lowercase hex
# characters encoding GlobalTrajectoryContentId SHA-256; empty means absent.
# Neither identifier is authentication, freshness, or motion authority.
string<=160 trajectory_representation_profile_id
string<=64 trajectory_content_id_sha256

# Measured wall/steady elapsed time around the backend attempt. Zero is allowed
# when no call was attempted or the measured interval rounded to zero.
uint64 solver_elapsed_ns

# Independent missing-evidence bits. A set bit means the named proof input or
# witness was absent from this shadow result. Clearing a bit does not claim that
# another layer is present or valid. In particular, zero missing_evidence_mask
# does not change the UNCERTIFIED candidate-only state and never grants motion.
uint32 MISSING_EVIDENCE_PASSAGE_GEOMETRY=1
uint32 MISSING_EVIDENCE_VERIFIED_CORRIDOR=2
uint32 MISSING_EVIDENCE_CONTINUOUS_RANGE_WITNESS=4
uint32 MISSING_EVIDENCE_ORDERED_PASSAGE_WITNESS=8
uint32 MISSING_EVIDENCE_TERMINAL_STOP_WITNESS=16
uint32 MISSING_EVIDENCE_BRAKING_WITNESS=32
uint32 MISSING_EVIDENCE_TRACKING_TUBE=64
uint32 MISSING_EVIDENCE_CONTROLLER_PROFILE=128
uint32 MISSING_EVIDENCE_FRESHNESS_BINDING=256
uint32 MISSING_EVIDENCE_START_CAPTURE=512
uint32 missing_evidence_mask

# No controller may consume this message as a setpoint, trajectory source, mode
# request, readiness decision, or fallback. A future executable pipeline must
# use a distinct privately sealed interface rather than extending this schema.
