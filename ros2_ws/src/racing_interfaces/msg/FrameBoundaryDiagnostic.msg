# Diagnostic evidence only. No velocity, steering target or passage authority.
# header is publication time; source_stamp is the actual image event, or zero
# for watchdog/scope events. All masks are zero unless status is OBSERVED.
std_msgs/Header header
builtin_interfaces/Time source_stamp
builtin_interfaces/Time pose_stamp
# Zero for inputs rejected before admission and for events without an image.
uint32 source_frame_index
uint64 source_instance
uint64 scope_generation
bool target_epoch_valid
uint32 target_epoch
uint64 world_epoch
string world_frame
string calibration_id
uint64 hypothesis_id
bool diagnostic_only

uint8 STATUS_DISABLED=0
uint8 STATUS_WAITING=1
uint8 STATUS_AWAITING_POSE=2
uint8 STATUS_REJECTED=3
uint8 STATUS_MISSING=4
uint8 STATUS_TENTATIVE=5
uint8 STATUS_OBSERVED=6
uint8 STATUS_UNMATCHED=7
uint8 STATUS_AMBIGUOUS=8
uint8 STATUS_EXPIRED=9
uint8 STATUS_SCOPE_CHANGED=10
uint8 STATUS_SHAPE_UNSUPPORTED=11
uint8 STATUS_INVALID_INPUT=12
uint8 status
uint32 observation_count

uint8 SIDE_LEFT=1
uint8 SIDE_RIGHT=2
uint8 SIDE_TOP=4
uint8 SIDE_BOTTOM=8
uint8 supported_side_mask
uint8 unknown_side_mask
uint8 image_contact_mask

# Coverage axes in the current optical image; never a signed movement command.
uint8 VIEW_UNAVAILABLE=0
uint8 VIEW_COMPLETE_BOUNDARY=1
uint8 VIEW_HORIZONTAL=2
uint8 VIEW_VERTICAL=3
uint8 VIEW_BOTH=4
uint8 view_requirement
float64 max_source_age_s
