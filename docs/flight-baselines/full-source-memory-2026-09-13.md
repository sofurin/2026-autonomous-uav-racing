# Bounded full-source memory during partial observations — 2026-09-13

A complete observation was previously retained through a same-image full/partial merge, but disappeared on the next partial-only image. The track store now retains a short-lived original full source for the same confirmed gate while current partial observations continue updating the parent record.

## Contract and limits

- FullPassageSource version 1 remains an exact-image complete source. Version 2 explicitly denotes a remembered source. Its original event timestamp, full-producer sequence, plane, modeled opening, nominal budget and source-time bounds remain unchanged.
- Version 2 is attached only by the track store after identity association. Incoming observations cannot inject version 2. Shape, model, budget, nearby plane/rectangle orientation and nominal overlap must remain compatible. Association is conditional, not proof of physical identity.
- Both original-source age and elapsed steady-clock time are bounded by 0.5 seconds. New partial images do not refresh either original timestamp. Invalid input, reset, ambiguity, missing active target, insufficient quality and support gaps discard memory. A new complete source may replace it.
- Parent partial geometry, completeness, source mask, uncertainty, and direct opening availability do not change. Unknown angular bounds remain unknown. Source-time bounds are not propagated current-time bounds, and retained geometry is not certified free space.
- Polling clears expired version-2 references from the store result while a more recent partial candidate can remain current. The ROS node does not republish the same image solely to erase metadata; any future receiver using a retained message must independently check original-source age at use. This prevents duplicate-image publications from masquerading as new observations.
- The executor does not consume full_source. This change does not enable partial-observation execution, enlarge a crossing region, or change speed/acceleration limits. The 0.5-second horizon is a bounded initial retention policy, not a flight-calibrated guarantee.

## Verification

31 C++ tests passed: store 15, observation 9, MINCO 7. Added coverage checks current partial motion without overwriting old geometry, source and wall-time expiry, polling expiry while the parent remains fresh, two-gate identity separation, injected/future/expired sources, budget/model mismatch, invalidation, reset and ambiguity. Incremental compilation produced no warnings.

A real isolated ROS node run also passed full-to-partial reference serialization with original timestamps, same-image merge retention, one/two/three gate candidate construction, duplicate/absence/epoch handling, and existing ingress fault checks. It used a recorded partial-observation fixture with synthetic full observations, VIO and timing: this is integration validation, not a faithful rosbag replay or real flight. No flight outputs or hardware were involved. Results are in the adjacent JSON.

Commands used the existing isolated Humble build: cmake build targets unified_passage_shadow_node and the three unified_passage test executables, followed by matching ctest tests. Runtime: tools/verify_unified_passage_runtime.py with the rebuilt node, ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=186. Logs: /tmp/full-memory-final-tests.log and /tmp/full-memory-runtime.log.

## NUC read-only check

SSH succeeded at 10.123.183.126 on 2026-09-13 around 16:56–16:59 +08. SSH and Docker services were active, failed-service count zero, CPU about 55 C, RAM approximately 2.4 GiB available. DMI confirms one physical 4 GB module and an empty second slot. Root disk had 49 GB available (89% used).

The ROS container was stopped with exit code 255, OOMKilled=false, and no error detail. Existing logs do not establish why it exited. No camera or flight controller was enumerated; the user confirmed both were unplugged. These findings support an idle, reachable host, not sensor/VIO/flight readiness. No deployment, container start or arming was performed. Full read-only probe outputs are under /home/lenovo/uav/analysis/nuc-health*-20260913.json.

## Next integration boundary

Joint estimation must relate current partial constraints to the remembered source while accounting for pose drift and model uncertainty. Measured gate inner dimensions and a defensible rectangle in-plane orientation error are still outstanding. Only after those are represented and the current feasible crossing region is checked should the executor use this data. Compare recorded-data availability and candidate continuity before claiming faster or more robust flight.
