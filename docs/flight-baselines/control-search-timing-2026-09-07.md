# Preserve normal inter-gate height search and discard paused integration time

This controller candidate is based directly on the flown `c9b30f3`, separate
from the shared perception/planning worktree. It does not include the withdrawn
local search-height restriction. No NUC deployment or flight start is performed.

## Inter-gate acquisition requirement

A gate at a different height may be unavailable after the preceding crossing.
This is an expected search phase, not evidence that perception must produce
continuous guidance between gates. The successful recording acquired its second
gate after about 4.25 seconds without guidance. Aircraft altitude increased
from about 1.25 to 1.72 m; those aircraft heights are not measured gate-centre
heights. The latest failed recording also lacks a side of the frame, so its
failure is not explained by height difference alone.

Two added deterministic tests exercise the actual controller's public interface:
cross gate one, supply no guidance for 4.3 seconds, then provide intermittent
fresh observations of a second gate 0.5 m above or below the first. The vehicle
follows public setpoints with ideal tracking, and vertical error is recomputed
against the fixed synthetic gate height. Both tests pass on unmodified
`c9b30f3`: search can exceed a 0.25 m height change, keeps horizontal position
and heading fixed during blindness, and enters alignment after enough new
observations. They do not simulate camera visibility, real dynamics or VIO,
and do not demonstrate a second-gate crossing or six-gate flight success.

## Confirmed defect and minimal correction

`GateSearchHold` already holds the provisional target during a brief guidance
dropout. That branch did not update `search_last_update_s_`. When guidance
returned, or the grace period expired and blind scanning resumed, the next
update integrated the paused time as additional movement.

Two regression tests fail on the base controller: at 10 Hz with a 0.15 m/s
target rate, one held update leads to a 0.03 m subsequent target increment
instead of 0.015 m, for both resumed vertical scanning and fresh lateral coarse
correction. This measures setpoint movement, not physical aircraft speed.

The fix advances the search clock while holding the target. It changes one
assignment and leaves the search range, scan rate, normal acquisition logic,
observation thresholds, yaw policy, gate counting and arming settings intact.
It does not integrate corrections using stale guidance.

The latest failed recording had zero valid guidance throughout the second-gate
window. This provisional-target dropout defect therefore does not explain its
persistent blind search and is not presented as a second-gate visibility fix.
The remaining task is to obtain a usable second-gate observation when the side
is clipped; merely stopping vertical search or requiring continuous guidance
does not address that task.

## Verification

The full controller library and ROS executable build successfully. Both CTest
targets pass: 129 controller tests and 50 six-gate tests, 179 total, including
the four added tests. The height-search tests also passed before the change;
the two paused-time regression tests failed before and pass after it.

Evidence is in the main workspace at
`analysis_outputs/version_audit_20260907/control_search_timing/`: failing-test
log, final build/CTest logs and both GTest XML files. This is a local tested
candidate, not a deployed or flight-validated controller.
