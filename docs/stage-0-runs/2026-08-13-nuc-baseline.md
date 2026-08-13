# Stage 0 run: NUC baseline audit on 2026-08-13

## Result

The current NUC software gate passed: the audited source state was archived and
imported into clean Git snapshot commits, those commits rebuilt from an empty
isolated prefix, all project-owned `uav_*` tests passed, and the C++ obstacle
detector produced results comparable to the historical Python detector on the
same offline D435 segment.

Stage 0 as a whole is **not complete**. The disarmed live-input gate passed,
but the frozen runtime dependencies do not yet have a canonical distribution
path, raw stereo rosbag recording did not retain the full camera rate, and five
consecutive square-gate flights with complete retained bags have not been
completed.

## Audited runtime

- Host: `nuc-13`, Intel i5-1340P, 3.4 GiB visible RAM and 17 GiB swap.
- Container: `ros2_humble_main`, image `ros2:humble-desktopV1.0`.
- Runtime workspace: `/home/zjutdeus/docker_ws/uav`.
- Runtime packages: `uav_bringup`, `uav_controller`, `uav_perception`,
  OpenVINS, `px4_msgs`, and `px4-ros2-interface-lib`.
- Current hardware entry point:
  `ros2 launch uav_bringup hardware.launch.py mission_profile:=obs_crossing`.
- The container was started idle for this run. No RealSense, OpenVINS, XRCE,
  PX4 control, or flight mission process was started.

The `uav` workspace root and the three `uav_*` packages are not Git
repositories. OpenVINS was at `69488123ed93` with 11 working-tree entries.
The separate competition repository was at `22b31dd7c29a` on
`codex/d435-px4-vio-foundation` with 47 working-tree entries. These dirty counts
were unchanged after the build and test run.

## Snapshot evidence

The immutable working-state snapshot is stored on the NUC at:

```text
/home/zjutdeus/docker_ws/stage0_baselines/20260813T184000+0800
```

It is 151 MiB, mode `0700`, and contains:

- `uav-project-sources.tar.gz`;
- `open-vins-working-tree.tar.gz` and a binary Git patch;
- `racing-working-tree.tar.gz` and a binary Git patch;
- the reviewed OpenVINS calibration directory;
- container/image inspection records;
- Git state, bag inventory, and prior log inventory;
- SHA-256 manifests.

Every archive was listed successfully and every original SHA-256 entry passed
verification before the container was started.

## Immutable Git baselines

The three captured source trees were imported without modifying the runtime
working directories. Clean snapshot repositories are stored at:

```text
/home/zjutdeus/docker_ws/stage0_git_baselines/20260813T184000+0800
```

Each repository has branch `stage0/nuc-20260813T184000+0800`, annotated tag
`stage0-nuc-20260813T184000+0800`, and a self-contained verified Git bundle
under the snapshot evidence directory:

| Snapshot | Commit | Parent | Files |
| --- | --- | --- | ---: |
| NUC `uav_*` runtime | `af0053d3506c7737bbb2f4bb3d839df0cd4a5c7b` | root | 40 |
| OpenVINS working tree | `ba8b0c70651f13fb2ee5547d78405629cf0dcf35` | `69488123ed9362dd44b6f28e7f4680abbff1442b` | 444 |
| Competition working tree | `60e35985b84a1924e1d0ecfee6909dee105324cc` | `22b31dd7c29a13b835d8ab2b83d34feaae0eeb35` | 191 |

`MANIFEST.txt`, the three bundles, and `SHA256SUMS` are stored at
`evidence/git-baseline`. Bundle verification, ref enumeration, and all hashes
passed. All three snapshot worktrees were clean after final verification.

## Isolated build

Build root:

```text
/home/zjutdeus/docker_ws/stage0_builds/20260813T184000+0800
```

Only `/opt/ros/humble/setup.bash` was sourced before the build. The old
`uav/build` and `uav/install` directories were not used. Parallelism was limited
to one because of the NUC memory limit.

Eight packages built successfully from an empty prefix in 24 minutes 29
seconds: `ov_core`, `px4_msgs`, `uav_perception`, `ov_init`, `px4_ros2_cpp`,
`ov_msckf`, `uav_controller`, and `uav_bringup`.

OpenVINS emitted Eigen and deprecated ROS-header warnings but no build errors.

The immutable Git snapshots were then rebuilt independently into:

```text
/home/zjutdeus/docker_ws/stage0_builds/
  20260813T184000+0800-git-baseline
```

This second build also completed all eight packages in 24 minutes 33 seconds.
Its project test run reported 55 tests, zero errors and zero failures; the three
launch-contract tests also passed. Two tracked Python cache files regenerated
by pytest were restored to their snapshot contents after their paths were
validated. Build/test logs, the preflight shell-initialization failure, the
final summary, and SHA-256 checks are retained at
`evidence/git-baseline-build`.

## Reproducible repository migration

The archived NUC competition working tree at
`60e35985b84a1924e1d0ecfee6909dee105324cc` is not a valid migration
candidate. Its source-root VIO contract run reproducibly reported 5 failures
and 7 passes, including old `/vio/imu` and launch-structure expectations that
disagree with its implementation. Redirecting Python bytecode to a separate
cache produced the same result, ruling out the archived `__pycache__` files as
the remaining cause. The failed-run logs and hashes are retained at
`evidence/racing-snapshot-build`.

The current repository candidate was transferred as a complete Git bundle and
checked out without changing either NUC working repository:

```text
commit: 7a865424929e95d2eda62b13c2cd4aabc226aa6a
bundle SHA-256: 3a8b79fa3e436b609662c1c514f9c96ccb86b823d74a0eea10c566a111ca75c4
candidate: /home/zjutdeus/docker_ws/stage0_candidate_repos/
  20260813T184000+0800/racing-current
```

Using the clean Git-baseline install as its underlay, this candidate passed all
13 repository VIO contract tests, built all six `racing_*` packages in 21.8
seconds, and reported 139 workspace tests with zero errors, failures, or skips.
The candidate worktree remained clean and the container was restored to
`exited`. Logs and hashes are retained at `evidence/racing-current-build`.

This validates the repository overlay on the audited NUC. It does not yet make
the NUC image independently reproducible: `dependencies.repos` imports PX4,
`px4_msgs`, and XRCE Agent, but the frozen OpenVINS and `uav_controller`
snapshot commits exist only in local bundles. They need a controlled remote or
must be migrated into the repository before a new machine can construct the
same underlay.

## Disarmed live-input validation

The candidate overlay and frozen baseline underlay were then exercised against
live inputs with the aircraft disarmed. No mission or control node was running,
there were no publishers on `/fmu/in/*`, and no arming or flight command was
issued. PX4 `VehicleStatus` reported arming state `1`, matching the message
constant for `DISARMED` in the pinned interface.

The project XRCE health check passed against the live FMU session. A 45-second
static input sample observed approximately:

| Signal | Observed rate or quality |
| --- | ---: |
| D435 camera info | 30 Hz |
| D435 infrared 1 | 30 Hz |
| D435 infrared 2 | 30 Hz |
| PX4 IMU bridge | 100 Hz |
| VIO odometry | 59.6 Hz |
| Static VIO displacement | 0.35 mm |
| VIO timestamp latency P95 | 13.2 ms |

No VIO position jump was observed during that sample. These results validate
the read-only sensor, VIO and PX4 DDS input path; they do not validate Offboard
commands, arming, motors or flight behavior.

The camera itself sustained approximately 30 Hz, but raw stereo rosbag trials
with the default cache and a 512 MiB cache did not retain the complete input
rate. Recording throughput therefore remains open. A future flight bag cannot
be accepted merely because a bag directory exists: the retained topic counts
and rates must pass the stage-0 acceptance check.

## Tests

All current project-owned tests passed from the isolated build:

- `uav_perception`: 5/5 obstacle-detector GTests;
- `uav_controller`: 41/41 mission-controller GTests;
- `uav_controller`: 3/3 launch-contract pytests;
- landing policy, VIO prediction gate, and VIO sanity latch tests;
- `uav_bringup`: no CTest tests registered.

`px4_ros2_cpp` ran 67/67 pure unit tests successfully. Its FMU integration
suite timed out while waiting for an FMU because this software-only run
deliberately did not start PX4. Its upstream checkout also reports pre-existing
copyright/cpplint failures and an uncrustify timeout. These are recorded as
upstream/integration boundaries and are not counted as failures of the
project-owned `uav_*` gate.

OpenVINS registers no CTest tests in this checkout. Its runtime behavior must be
validated by replay and by the disarmed live-input gate.

The reviewed calibration bundle was inspected in place. Its IMU chain uses
`/px4/imu`, and its two camera chains use
`/camera/realsense2_camera/infra1/image_rect_raw` and
`/camera/realsense2_camera/infra2/image_rect_raw`, matching the frozen topic
contract. This verifies file references, not live initialization or numerical
flight performance.

## Detector replay comparison

The original successful square-gate flight bag referenced by historical notes
was not present on the NUC. The available comparison source was the first 65
seconds of:

```text
/home/zjutdeus/docker_ws/ring_bags/ring-d435-20260810-163059
```

This 186.05-second D435 bag contains 4,168 depth frames and includes the 5-second
and 45-second frames retained as square-gate samples. The current C++ and
historical Python detectors consumed the same legacy camera topics at the same
time. Their outputs were remapped into isolated namespaces.

| Detector | Processing cycles | Valid detections / poses | Valid share |
| --- | ---: | ---: | ---: |
| Current C++ `uav_perception/obs_detector` | 270 | 73 | 27.0% |
| Historical Python `square_gate_detector` | 294 | 77 | 26.2% |

The median reported centers differed by about 7 mm in x, 18 mm in y, and 7 mm
in z. Comparing the sampled point sets without assuming identical timer phases,
the Python-to-C++ nearest-pose distance had a 3.9 cm P95. The reverse P95 was
10.3 cm because C++ covered an additional trajectory endpoint. This supports
geometric parity on this segment, but it is not an accuracy measurement against
ground truth and cannot replace a successful-flight bag replay.

Raw logs, pose streams, counts, statistics, and their SHA-256 manifest are at:

```text
/home/zjutdeus/docker_ws/stage0_baselines/
  20260813T184000+0800/evidence/replay-65s
```

## Remaining gates

1. Publish the reviewed OpenVINS and NUC runtime revisions to controlled
   remotes and lock them in the dependency manifests, or migrate their required
   runtime code into this repository; then build the complete NUC image from
   that canonical source path.
2. Select and verify a rosbag storage/cache/topic configuration that retains
   the required D435, VIO, perception and PX4 topics at the acceptance rates.
3. Under the designated operator's control, complete five consecutive
   square-gate flights with complete bags and no takeover, collision, VIO reset,
   stale target, or incomplete recording.
