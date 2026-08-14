# NUC integration

## Runtime ownership

The current aircraft rollback source remains:

```text
host:      /home/zjutdeus/docker_ws/uav
container: /root/docker_ws/uav
container: ros2_humble_main
```

Do not clean, reset, rebuild over or replace that directory during migration.
The candidate repository is built in a sidecar directory with independent
build/install/log prefixes. Only a reviewed commit may later become a
deployment candidate.

The NUC has only about 3.4 GiB of visible RAM. Builds must be sequential, and
runtime tests must monitor swapping, frame rate and rosbag retention rather
than assuming the large swap file makes latency acceptable.

## Existing container baseline

Normal integration reuses the deployed environment:

```text
container: ros2_humble_main
image:     ros2:humble-desktopV1.0
image ID:  sha256:fe50a0e175ecdeff9e8ad9f9e1b45138741f2b545649a477afba35337395041d
mount:     /home/zjutdeus/docker_ws -> /root/docker_ws
```

The NUC-authoritative `px4_msgs`, `px4_ros2_cpp` and OpenVINS sources are
inside the repository. There is intentionally no second `/opt/px4_msgs`
underlay.

Start or enter the existing idle container from the host:

```bash
./scripts/start_ros2_container.sh
```

Do not run `scripts/environment.sh nuc build` during normal integration. The
Dockerfile is a disaster-recovery candidate, not the deployed flight baseline;
using a rebuilt image requires a separate compatibility and propeller-off gate.
Entering the existing container starts no camera, XRCE Agent, controller or
flight mission.

## Clean candidate build

Inside the existing container, from the candidate source root:

```bash
./scripts/build_workspace.sh --test \
  --stage /root/docker_ws/uav_deploy/<commit>
```

The stage path must be empty. The script verifies the protected baseline,
clears inherited overlays, builds only the NUC package closure and confirms
every `ros2 pkg prefix` points into the new install.

Before any hardware process is started, retain:

- Git commit and `git status --porcelain`;
- `dependencies.lock.yaml`;
- build/test logs;
- install file manifest and SHA-256 list;
- container image ID and mount list.

## Hardware launch boundary

The only current hardware composition entry is:

```text
uav_bringup/hardware.launch.py
```

It owns D435, IMU bridge, OpenVINS, odometry bridge, mission controller and,
by default, `MicroXRCEAgent udp4 -p 8888`. The old XRCE systemd service must
remain disabled so two processes cannot own the same port.

Available preserved profiles are:

| Profile | Controller | Evidence boundary |
| --- | --- | --- |
| `hover` | guarded `obs_crossing_flight_node`, zero forward distance | build/test plus limited prior Offboard evidence; new candidate not flight-approved |
| `square` | preserved `waypoint_flight_node` square/hover behaviour | real takeoff evidence exists, but retained attempts failed after VIO loss |
| `obs_crossing` | current C++ single-obstacle controller | build/unit-test only; no retained successful traversal |

The guarded profiles use a separate start service, do not send a ROS arming
command and wait for operator/RC arming. Do not change those launch parameters
during repository normalization.

Starting this launch is a hardware action, not a build test. It belongs only in
the staged acceptance procedure with propellers removed or in an approved
flight area under the designated operator.

## Propeller-off acceptance

With the candidate install sourced and the aircraft physically made safe:

1. confirm exactly one XRCE Agent and one owner of UDP 8888;
2. confirm D435 IR streams and camera info at the configured rates;
3. confirm PX4 IMU timestamps, frame convention and monotonicity;
4. run OpenVINS static quality checks and record reset/drop events;
5. confirm PX4 topics use the expected version suffixes;
6. enumerate publishers on every `/fmu/in/*` topic and require one controller
   generation only;
7. exercise start, abort, estimator loss and stale perception without motors;
8. retain bag, console output, resource use and PX4 ULog.

Passing these checks does not authorize propellers-on flight.

## QGroundControl through the NUC

The old `socat` service used a per-datagram fork mode and produced thousands of
processes. It is disabled on the NUC and must not be restored.

The replacement is a bounded single-process UDP relay. Installing it leaves it
disabled:

```bash
sudo ./scripts/install_mavlink_proxy_service.sh
```

Set the exact QGroundControl workstation address in
`/etc/default/racing-mavlink-proxy`:

```text
MAVLINK_GCS_ALLOWED_CIDR=<GCS_WIFI_IP>/32
```

Keep a matching UFW interface/source rule. Only after a propeller-off
bidirectional test may the designated operator enable it:

```bash
sudo ./scripts/install_mavlink_proxy_service.sh --enable-now
```

The relay holds one GCS peer until its idle timeout, refuses a second listener
instance and runs with systemd task, memory and restart limits. QGroundControl
is still a control authority capable of sending MAVLink commands.

## Deployment and rollback

The candidate must pass the gates in [`architecture.md`](architecture.md).
Temporary exported source used for validation is not a second maintained
repository and is removed after cutover. The final deployed checkout remains
the single `/home/zjutdeus/docker_ws/uav` repository; accepted installs live in
`/home/zjutdeus/docker_ws/uav_deploy/<commit>` and may be selected through an
explicit `current_install` pointer or equivalent service environment update.
Do not copy individual files into the rollback workspace.

Rollback means stopping the candidate processes and selecting the untouched
baseline deployment. It does not mean running `git reset --hard` or
`git clean -fdx` in the live `/uav` tree.

## Evidence vocabulary

Use these labels exactly:

- **static:** source/config inspection only;
- **build:** clean compilation and tests;
- **disarmed:** live sensors or PX4 transport, motors unavailable;
- **propeller-off:** command and failure-path runtime checks;
- **flight:** retained bag/ULog/video from a controlled physical flight.

Never promote a result to a higher level without its corresponding evidence.
