# Lifecycle of an OPTIONAL mission-scoped, local complete-gate preview.
# This is not a crossing receipt or global course progress. Local slot indices
# restart in each scope; configured course topology is only a preview assumption.
# Receivers must discard every cached selection/result on EACH scope message,
# including for a late subscription, then require the exact source instance,
# world/clock epochs and source image stamp >= source_floor in later results.
# Inactive scopes have source_instance=0 and accept no result. The independent
# partial-passage output retains its own target_epoch and lifecycle contract.
std_msgs/Header header
bool shadow_only
bool candidate_only
uint8 STATUS_WAITING_FOR_EPOCH=0
uint8 STATUS_ACTIVE=1
uint8 STATUS_CLOCK_INVALID=2
uint8 STATUS_SOURCE_EXHAUSTED=3
uint8 status
bool has_target_epoch
uint32 target_epoch
uint64 generation
uint64 tracker_source_instance
uint64 world_frame_epoch
uint64 monotonic_clock_epoch
builtin_interfaces/Time source_floor
