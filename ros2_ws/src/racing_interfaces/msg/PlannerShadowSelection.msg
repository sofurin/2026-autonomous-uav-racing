# Read-only observability for one SerpentineGateSelector result. This message
# is designed for /planning/shadow/selection and rosbag replay. It contains no
# trajectory, control setpoint, crossing proof, future gate list, or gate
# geometry, and never grants planning, crossing, controller, or vehicle-motion
# authority.
#
# Tracker-update diagnostics have a different publication cadence and describe
# association rather than selection. They are deliberately not merged here;
# if needed, they will use a separately versioned message and topic.

# This field MUST be true for every publisher of this schema. A receiver MUST
# discard a false value; a true value is still diagnostic-only and grants no
# authority.
bool shadow_only

# Header of the world-aligned input snapshot evaluated by the selector. stamp
# is the numeric event time passed to the tracker/selector, scoped by the clock
# epoch below; frame_id names its fixed world frame. A zero stamp is invalid:
# this boundary reserves it for an unassigned event and requires an exact,
# nonzero sec/nsec identity token.
std_msgs/Header header

# Snapshot provenance copied without relabeling. A valid snapshot requires all
# three identities and batch_revision to be nonzero. An unavailable/invalid
# snapshot uses zero for all four fields; status and reason carry the error.
uint64 tracker_source_instance
uint64 world_frame_epoch
uint64 monotonic_clock_epoch
uint64 batch_revision

# Stable SerpentineSelectionStatus wire values. Unknown values are diagnostic
# schema incompatibility and MUST NOT be interpreted as target authority.
uint8 STATUS_TARGET_READY=0
uint8 STATUS_NEED_MORE_EVIDENCE=1
uint8 STATUS_AMBIGUOUS=2
uint8 STATUS_REACQUIRE_PENDING=3
uint8 STATUS_COURSE_COMPLETE=4
uint8 STATUS_RESET_REQUIRED=5
uint8 STATUS_INVALID_INPUT=6
uint8 status

# Stable SerpentineSelectionReason wire values. These constants correspond
# one-to-one with racing_planning::SerpentineSelectionReason.
uint8 REASON_NONE=0
uint8 REASON_TARGET_RESOLVED=1
uint8 REASON_CANDIDATE_TRACKS_INSUFFICIENT=2
uint8 REASON_PROJECTION_NUMERIC_INVALID=3
uint8 REASON_NO_ROBUST_HYPOTHESIS=4
uint8 REASON_MULTIPLE_ROBUST_HYPOTHESES=5
uint8 REASON_HYPOTHESIS_BUDGET_EXHAUSTED=6
uint8 REASON_UNSELECTED_TRACK_CONFLICT=7
uint8 REASON_REBIND_NO_CANDIDATE=8
uint8 REASON_REBIND_MULTIPLE_CANDIDATES=9
uint8 REASON_REBIND_FUTURE_SLOT_CONFLICT=10
uint8 REASON_TARGET_LEASE_EXPIRED=11
uint8 REASON_COURSE_COMPLETED=12
uint8 REASON_INVALID_SNAPSHOT=13
uint8 REASON_SNAPSHOT_PROVENANCE_MISMATCH=14
uint8 REASON_SNAPSHOT_ROLLBACK=15
uint8 REASON_RESET_LATCHED=16
uint8 REASON_NUMERIC_ENVIRONMENT_UNSUPPORTED=17
uint8 REASON_DUPLICATE_ELIGIBLE_TRACK_ID=18
uint8 REASON_CANDIDATE_LIMIT_EXCEEDED=19
uint8 REASON_REBIND_ALIAS_BUDGET_EXHAUSTED=20
uint8 REASON_INTERNAL_FAILURE=21
uint8 REASON_SNAPSHOT_TIME_INVALID=22
uint8 REASON_INTERNAL_PLAN_UNAVAILABLE=23
uint8 REASON_REBIND_UNCERTAIN_CANDIDATE=24
uint8 reason

# The eight bounded scalar diagnostics from exactly this selector call. They
# expose aggregate evidence only, never identity or geometry of future gates.
# A zero left because the selector returned before that field's stage means
# not evaluated, rather than proof of an empty population. If numeric
# conversion ever saturates, UINT32_MAX means a saturated lower bound.

# Bounded eligible-scan result. It is exact unless the configured candidate
# limit was exceeded, in which case the scan stops at limit+1 and this is a
# lower bound on all eligible input tracks.
uint32 eligible_candidate_count

# Current configured leg size during acquisition or incremental reconciliation,
# even if that call locks the leg and returns TargetReady. It is 1 only when the
# call entered an already locked non-incremental active leg. Zero means selection
# returned before either stage established it.
uint32 required_candidate_count

# Initial/rebase acquisition: exact count of eligible candidates with valid
# course projections. Incremental reconciliation: exact count of unplanned
# eligible candidates projected before row filtering.
uint32 projected_candidate_count

# Leg-acquisition only: exact count of complete hypotheses actually evaluated.
# Budget-exhausted output does not include hypotheses left unexamined.
uint32 evaluated_hypothesis_count

# Leg-acquisition only: retained robust hypotheses, capped at 2. A value of 2
# means at least two robust hypotheses and therefore ambiguity.
uint32 robust_hypothesis_count

# Active-target resolution only: exact remaining possible count after
# future-slot conflicts are excluded, and the conservative certainly-compatible
# count within that remaining bounded eligible set.
uint32 rebind_possible_candidate_count
uint32 rebind_compatible_candidate_count

# During acquisition, 1 means at least one unselected candidate conflict (the
# scan returns on the first); during rebind it is the exact future-slot conflict
# count within the bounded eligible set.
uint32 conflict_candidate_count

# Only the current active logical target may be named. has_active_target is true
# exactly when STATUS_TARGET_READY and REASON_TARGET_RESOLVED are both emitted;
# that status/reason pair also requires has_active_target=true. If false, every
# active_* integer field MUST be zero and active_target_rebound MUST be false.
# If true, active_source_track_id MUST be nonzero. The track identity is
# source-local inside tracker_source_instance, not a permanent gate identity.
bool has_active_target
uint64 active_leg_index
uint64 active_slot_index
uint64 active_course_index
uint64 active_source_track_id
bool active_target_rebound
