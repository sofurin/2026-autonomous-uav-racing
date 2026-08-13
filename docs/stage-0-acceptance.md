# Stage 0 baseline acceptance

Stage 0 freezes the already demonstrated square-gate flight stack before new
perception or planning features are added. Hardware inventory is intentionally
tracked separately and is not part of this document.

## Frozen runtime topic contract

The flight baseline uses these topics:

| Signal | Topic |
| --- | --- |
| PX4 IMU converted to ROS FLU | `/px4/imu` |
| D435 left infrared image | `/camera/realsense2_camera/infra1/image_rect_raw` |
| D435 right infrared image | `/camera/realsense2_camera/infra2/image_rect_raw` |
| OpenVINS odometry | `/ov_msckf/odomimu` |
| OpenVINS pose fallback | `/ov_msckf/poseimu` |

Do not add aliases for the previous `/vio/imu` or `/camera/camera/*` names.
Calibration bags, generated OpenVINS files, perception defaults and flight
recordings must use the same contract.

Verify the live graph on the NUC while the aircraft is disarmed:

```bash
ros2 topic list
ros2 topic hz /px4/imu
ros2 topic hz /camera/realsense2_camera/infra1/image_rect_raw
ros2 topic hz /camera/realsense2_camera/infra2/image_rect_raw
ros2 topic hz /ov_msckf/odomimu
```

Expected nominal rates are approximately 100 Hz for IMU and 30 Hz for each
infrared image. Record measured rates in the test log; nominal values are not a
substitute for a live measurement.

## Runtime dependency capture

The exact source revisions that produced the successful flight must be
captured from the NUC. Do not replace them with the latest upstream revisions.

After sourcing the same underlay used for flight, locate both packages:

```bash
ros2 pkg prefix uav_controller
ros2 pkg prefix ov_msckf
ros2 pkg executables uav_controller
```

Then run the read-only capture helper against the source directories:

```bash
OPENVINS_SOURCE_DIR=<OpenVINS-source-directory> \
UAV_CONTROLLER_SOURCE_DIR=<uav-controller-source-directory> \
  ./scripts/capture_runtime_dependencies.sh
```

The helper exits with status 4 if either checkout is dirty. It prints evidence
only and does not edit the dependency manifests.

For each corresponding source checkout, record:

```bash
git -C <source-directory> remote get-url origin
git -C <source-directory> rev-parse HEAD
git -C <source-directory> status --short
```

Add the immutable commits to `dependencies.repos` and
`dependencies.lock.md`. If either checkout contains local changes, preserve a
patch and review it before calling the dependency frozen. A clean container
build must install both packages rather than relying on an undocumented NUC
underlay.

## Calibration acceptance

The current reviewed configuration is expected at:

```text
/root/docker_ws/calibration-work/openvins-reviewed-20260804/estimator_config.yaml
```

Before flight, confirm that its referenced IMU and camera files exist and use
the frozen topics above. Re-stage the files with
`scripts/calibration/prepare_openvins.py` if the topic names are stale. Changing
topic names does not approve unreviewed numerical calibration results.

With the aircraft disarmed, validate OpenVINS initialization, covariance,
stationary drift, latency, resets and coordinate frames. Do not send estimator
output to PX4 until this input-only check passes.

## Software verification

From the repository root:

```bash
python3 -m pytest tests/test_vio_launch_contract.py -q
./scripts/build_workspace.sh --test
colcon test-result --verbose
```

Acceptance requires all 13 VIO contract tests and the complete workspace test
suite to pass in the pinned NUC environment. A host-only pytest run does not
prove that ROS packages build or that hardware topics are live.

## Five-flight square-gate gate

Use the existing manual-start flight entry point with automatic bag recording:

```bash
ros2 launch racing_bringup gate_alignment.launch.py
ros2 service call /offboard_mission/start std_srvs/srv/Trigger '{}'
```

Each attempt must start from a reset mission and tracker state. A run passes
only when the aircraft takes off, finds and aligns to the fixed square gate,
crosses, lands, records a complete bag, and requires no operator takeover. A
collision, VIO reset, stale target, incomplete bag or manual takeover resets
the consecutive-success count.

Record for every run:

- repository commit and OpenVINS/uav_controller commits;
- launch arguments and parameter files;
- bag path and terminal mission state;
- whether VIO reset, failsafe or operator takeover occurred;
- pass/fail result and a short failure explanation.

Stage 0 is complete only after five consecutive passing runs. The current
checkout cannot claim this gate from unit tests or historical recollection;
the five retained bags and run records are the evidence.

## Completion checklist

- [x] One repository-wide VIO and camera topic contract.
- [x] VIO contract regression tests pass locally.
- [ ] OpenVINS and `uav_controller` source revisions captured from the NUC.
- [ ] Clean pinned NUC environment builds and passes all tests.
- [ ] Reviewed OpenVINS files use the frozen topic contract.
- [ ] Five consecutive square-gate flights pass with retained bags.
