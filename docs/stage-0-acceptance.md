# Stage 0 baseline acceptance

Stage 0 freezes the already demonstrated square-gate flight stack before new
perception or planning features are added. Hardware inventory is intentionally
tracked separately and is not part of this document.

As of 2026-08-13, the NUC runtime source of truth is the non-Git workspace
`/home/zjutdeus/docker_ws/uav`, containing `uav_bringup`, `uav_controller`,
`uav_perception`, and a locally modified OpenVINS checkout. The `racing_*`
packages in this repository remain the reproducible migration target, not the
authority for claims about the current NUC runtime. See
[`stage-0-runs/2026-08-13-nuc-baseline.md`](stage-0-runs/2026-08-13-nuc-baseline.md)
for the first audited execution record.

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

The exact source state that produced the current NUC binaries must be captured
from the NUC. Do not replace it with the latest upstream revisions. A commit ID
is sufficient only for a clean Git checkout; the current `uav_*` directories
have no Git metadata and therefore require a content-addressed archive before
they can be imported into this repository.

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

The helper exits with status 4 if either Git checkout is dirty. It prints
evidence only and does not edit the dependency manifests. For a non-Git source
directory, record a tar archive, file inventory, and SHA-256 manifest instead
of inventing a revision.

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
underlay. The current NUC validation uses separate `build/install/log`
directories under `/home/zjutdeus/docker_ws/stage0_builds`; it must not reuse
`/home/zjutdeus/docker_ws/uav/build` or `install`.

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

For the current NUC `uav_*` runtime, source only ROS 2 Humble and build into a
new isolated prefix. Keep build parallelism at one on the 4 GB NUC:

```bash
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
export MAKEFLAGS=-j1

colcon --log-base <stage0-root>/log build \
  --base-paths /root/docker_ws/uav/src \
  --build-base <stage0-root>/build \
  --install-base <stage0-root>/install \
  --executor sequential \
  --packages-up-to ov_msckf uav_bringup uav_controller uav_perception \
  --cmake-args -DBUILD_TESTING=ON
```

Then test the project-owned runtime packages from the same prefix:

```bash
source <stage0-root>/install/setup.bash
colcon test \
  --base-paths /root/docker_ws/uav/src \
  --build-base <stage0-root>/build \
  --install-base <stage0-root>/install \
  --packages-select uav_perception uav_controller uav_bringup \
  --executor sequential \
  --return-code-on-test-failure
colcon test-result --test-result-base <stage0-root>/build --verbose
```

The reproducible repository migration must independently pass, from the
repository root:

```bash
python3 -m pytest tests/test_vio_launch_contract.py -q
./scripts/build_workspace.sh --test
colcon test-result --verbose
```

Acceptance requires the current NUC project tests, all 13 repository VIO
contract tests, and the reproducible workspace suite to pass in their declared
environments. Upstream tests that explicitly require a live FMU are recorded
as hardware integration gates rather than silently started during a software
build. A host-only pytest run does not prove that ROS packages build or that
hardware topics are live.

## Five-flight square-gate gate

For the current NUC C++ stack, use its manual-start hardware entry point with
bag recording enabled:

```bash
ros2 launch uav_bringup hardware.launch.py \
  mission_profile:=obs_crossing \
  record_bag:=true
```

Do not infer or issue an arming/start command from this document. The designated
operator must confirm the current service name, RC/manual-arm state, propeller
safety, PX4 health, and abort path from the live graph before each attempt.
The historical `racing_bringup/gate_alignment.launch.py` Python stack is
retained only in `archive/racing-donor-20260814`, Git history and the external
recovery archive. It is not part of the active deployment tree.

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
- [x] Current NUC `uav_*`, OpenVINS, container, calibration, logs, and bag
      inventories captured with SHA-256 manifests (2026-08-13 snapshot).
- [x] Current NUC project packages build from an empty isolated prefix and all
      registered `uav_*` tests pass (2026-08-13 software gate).
- [x] Captured `uav_*`, OpenVINS, and competition working trees imported into
      clean Git revisions, exported as verified bundles, and rebuilt from an
      empty prefix (2026-08-13 snapshot).
- [x] Historical donor candidate `7a86542` built all six `racing_*` packages
      on the NUC and passed 13 VIO contract plus 139 workspace tests from the
      frozen runtime underlay; this is archived evidence, not the active stack.
- [ ] Frozen OpenVINS and `uav_controller` revisions are available through
      controlled remotes in the dependency manifests or replaced by reviewed
      in-repository migrations, and the complete NUC image builds from them.
- [x] Reviewed OpenVINS files use the frozen topic contract (verified on the
      NUC on 2026-08-13).
- [ ] Five consecutive square-gate flights pass with retained bags.
