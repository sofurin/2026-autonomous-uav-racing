# Stage 0 run: NUC baseline audit on 2026-08-13

## Result

The current NUC software gate passed: the audited source state was archived,
the current runtime packages built from an empty isolated prefix, all
project-owned `uav_*` tests passed, and the C++ obstacle detector produced
results comparable to the historical Python detector on the same offline D435
segment.

Stage 0 as a whole is **not complete**. The current source state has not yet
been imported into immutable Git revisions, the live disarmed sensor/VIO graph
has not been revalidated from the isolated install, and five consecutive
square-gate flights with retained bags remain outstanding.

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

1. Import the captured `uav_*` source and OpenVINS patch into reviewed Git
   commits, then reproduce the isolated build from those commits.
2. With the aircraft disarmed, validate D435/IMU rates, OpenVINS initialization,
   covariance, latency, drift, resets, and coordinate frames from the isolated
   install.
3. Validate the live PX4 DDS/FMU integration without issuing arming or mission
   commands.
4. Under the designated operator's control, complete five consecutive
   square-gate flights with complete bags and no takeover, collision, VIO reset,
   stale target, or incomplete recording.
