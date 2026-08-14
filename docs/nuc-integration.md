# NUC Integration

> **Current-state note (2026-08-13):** the hardware runtime still lives at
> `/home/zjutdeus/docker_ws/uav` and uses the legacy `uav_*`/OpenVINS underlay.
> The commands below describe the target `racing_*` migration environment unless
> a section explicitly says "legacy runtime". Do not deploy the old dirty
> `/home/zjutdeus/docker_ws/2026-autonomous-uav-racing` checkout. See
> [`architecture.md`](architecture.md) and
> [`ADR-003`](decisions/ADR-003-canonical-source-and-legacy-runtime.md).

## Reproducible deployment ownership

The new `nuc` image owns the shared software underlay:

```text
/opt/upstream/
├── PX4-Autopilot/          # exact commit from dependencies.repos
├── px4_msgs/               # exact source commit
└── Micro-XRCE-DDS-Agent/   # exact source commit
/opt/px4_msgs/install/      # image-built ROS 2 underlay
/workspace/project/         # bind-mounted team repository
```

Build and enter it from the repository root:

```bash
cp .env.example .env
./scripts/environment.sh nuc build
./scripts/environment.sh nuc shell
./scripts/build_workspace.sh --test
```

The image starts idle. Only the designated operator starts camera, XRCE Agent
and flight processes. Multiple SSH users must not start duplicate hardware
owners.

## Legacy NUC ownership during migration

The NUC currently keeps the flight runtime and migration candidates outside
the canonical checkout:

```text
/home/zjutdeus/docker_ws/
├── uav/                             # current legacy flight workspace
├── 2026-autonomous-uav-racing/      # old dirty checkout; do not deploy
├── stage0_candidate_repos/          # isolated canonical candidates
├── stage0_git_baselines/            # immutable source snapshots
└── stage0_builds/                    # isolated build/test roots
```

Inside `ros2_humble_main`, the host directory is mounted at `/root/docker_ws`.
The legacy `uav` workspace remains the hardware baseline until the new NUC
image owns OpenVINS and the required bridge code and passes all migration gates.
None of the `stage0_*` directories may be sourced by a flight launch.

## Launch-owned real-PX4 DDS Agent

The real-PX4 UDP Agent is owned by the ROS 2 launch process, not by a boot
service. On a NUC that previously installed the legacy service, migrate once:

```bash
cd <canonical-checkout>
sudo ./scripts/disable_xrce_agent_service.sh
```

The migration stops the service, disables boot startup, and removes any Agent
process left in `ros2_humble_main`. It does not remove the existing narrow UFW
rules or ROS shell defaults.

After entering the container and sourcing the workspace, start the complete
low-hover stack with:

```bash
ros2 launch racing_bringup low_hover.launch.py
```

RViz is available from the same entry point but remains off by default to
avoid loading the NUC desktop during flight operation:

```bash
ros2 launch racing_bringup low_hover.launch.py start_rviz:=true
```

This launch starts `MicroXRCEAgent udp4 -p 8888`. If the Agent exits
unexpectedly, launch restarts it after two seconds; stopping the launch also
stops the Agent. Do not start another hardware launch that owns the same port.
A secondary launch can explicitly opt out with `start_xrce_agent:=false`, and
a different site port can be selected with `xrce_agent_port:=<port>`.

The NUC default OpenVINS configuration is
`/root/docker_ws/calibration-work/openvins-reviewed-20260804/estimator_config.yaml`.
Its IMU noise values come from the 10,799.739-second Allan recording. Set
`OPENVINS_CONFIG_PATH` or pass `openvins_config_path:=...` to test another
reviewed configuration without editing the launch file.

Starting this launch does not arm the aircraft or immediately execute the
mission. Automatic arming remains disabled and mission execution remains idle
until the operator uses the separate start interface.

While the launch is running, verify the complete PX4-to-ROS path with:

```bash
racing-xrce-health
```

The check requires the container and Agent process to be running, the PX4
Ethernet endpoint to respond, DDS discovery to complete, and
`/fmu/out/vehicle_status_v1` to be visible. It does not require or restart a
systemd Agent service.

## QGroundControl through the NUC

When QGroundControl is on a Wi-Fi workstation rather than the PX4 Ethernet
subnet, install the bounded single-process UDP proxy. Installation deliberately
leaves it disabled:

```bash
cd <canonical-checkout>
sudo ./scripts/install_mavlink_proxy_service.sh
```

Before enabling it, set `MAVLINK_GCS_ALLOWED_CIDR` in
`/etc/default/racing-mavlink-proxy` to the current workstation's `/32` address,
then perform a propeller-off bidirectional telemetry test. Enable it only after
that test:

```bash
sudo ./scripts/install_mavlink_proxy_service.sh --enable-now
```

The default endpoint is the NUC Wi-Fi address on UDP 14550. It forwards one
active QGC peer to the PX4 GCS endpoint at `10.41.10.2:14550`; another peer
cannot take over until the configured idle timeout expires. Restrict the
listener in UFW as a second boundary rather than exposing MAVLink to the whole
Wi-Fi network:

```bash
sudo ufw allow in on wlo1 proto udp \
  from <GCS_WIFI_IP> to any port 14550 \
  comment 'QGroundControl MAVLink'
```

In QGroundControl, add a UDP communication link with local port 14550 and the
NUC Wi-Fi address as a remote host on port 14550. The proxy does not arm the
aircraft or send commands by itself, but an attached ground station can issue
MAVLink commands and must be treated as a control authority.

The historical `socat` implementation used a per-datagram fork mode and caused
an unbounded process storm on the NUC. It must not be restored. The replacement
uses one process and two UDP sockets, rejects a second listener instance, and
has bounded systemd restart, task and memory limits.

## Gazebo GUI authorization

The simulation image runs as the same numeric UID as the NUC desktop user.
GNOME starts `scripts/authorize_gazebo_x11.sh` after login. The script
discovers Mutter's per-session Xauthority file and grants access only to the
host user matching `RACING_UID`; it does not disable X11 access control
globally and no longer authorizes container root.

The desktop entry is installed at:

```text
~/.config/autostart/racing-gazebo-x11.desktop
```

Inside the container, set `DISPLAY=:0` before launching the simulation. The
authorization is tied to the active graphical login and is refreshed
automatically at the next GNOME login.

## Validate a candidate on the NUC

Do not build or deploy the old dirty competition checkout. Transfer a verified
Git commit or bundle into an isolated directory under `stage0_candidate_repos`,
and use separate build, install and log roots under `stage0_builds`. The
2026-08-13 candidate was intentionally tested as an overlay on the frozen
legacy underlay; that procedure proves compatibility but not an independently
reproducible deployment.

For the target environment, build the complete `nuc` profile from the canonical
checkout using the commands under "Reproducible deployment ownership". It must
not source `/root/docker_ws/uav/install` or the old competition checkout.

## Default one-command simulation

After stopping any manually started duplicate PX4, Agent and camera-bridge processes:

```bash
ros2 launch racing_bringup bringup.launch.py \
  mode:=simulation \
  px4_model:=gz_team_racer \
  px4_world:=racing_empty
```

This launch owns four boundaries:

1. project TF through `racing_description`
2. PX4 SITL from the external `uav_test/src/PX4-Autopilot`
3. `MicroXRCEAgent udp4 -p 8888`
4. Gazebo-to-ROS color and depth image bridges

When some processes are already running, disable only those owners:

```bash
ros2 launch racing_bringup bringup.launch.py \
  mode:=simulation \
  start_px4:=false \
  start_camera_bridge:=false \
  start_xrce_agent:=true
```

## Model replacement boundary

The current model is selected by configuration rather than imported by perception or control code. The reproducible simulation image registers the project airframe during its build. Run the installer manually only in a legacy external PX4 checkout:

```bash
bash ros2_ws/src/racing_simulation/scripts/install_team_racer_px4.sh \
  --px4-dir /root/docker_ws/uav_test/src/PX4-Autopilot
```

Then select it normally:

```bash
ros2 launch racing_bringup bringup.launch.py \
  mode:=simulation \
  px4_model:=gz_team_racer \
  px4_world:=team_course \
  px4_model_pose:=-4,-3.65,0,0,0,0
```

Project-owned Gazebo resources belong under:

```text
ros2_ws/src/racing_simulation/models/
ros2_ws/src/racing_simulation/worlds/
```

The launcher prepends those directories to `GZ_SIM_RESOURCE_PATH`. A new top-level vehicle must also be registered as a valid PX4 `gz_*` target, or later use PX4 standalone mode with `PX4_GZ_MODEL_NAME`. This integration remains inside `racing_simulation`; camera, perception and PX4-control topic contracts do not change.

## Verified on 2026-07-12

- all six project packages built in `ros2_humble_main`
- `colcon test-result`: 9 tests, 0 failures
- the project launch started Micro XRCE-DDS Agent on UDP 8888
- the Agent established a session with the already-running PX4 SITL instance
- ROS 2 exposed `/fmu/in/*` and `/fmu/out/*` topics
- the running Gazebo bridge exposed `/camera/color/image_raw`

This proves the NUC ROS 2/PX4 simulation transport. It does not prove Offboard command behavior, real camera behavior, flight-controller serial transport or real flight safety.

## Legacy files retained during migration validation

The PX4 Gazebo-model submodule on the NUC contains uncommitted project work:

- modified `models/x500_depth/model.sdf` using a `realsense_d435` model
- untracked `models/realsense_d435/` including a large mesh
- untracked RoboCup obstacle models and `worlds/robocup_2025_baseline.sdf`
- untracked `robocup_2025/` scoring, route and vision-baseline scripts
- additional modifications to `OakD-Lite` and `x500_base`

The project now owns reviewed copies of the RoboCup 2025 baseline world,
obstacle models, course/scoring tools and a D435-compatible `x500_depth`
override under `racing_simulation`. The external PX4 checkout is still required
for SITL itself, but these migrated assets no longer depend on the dirty Gazebo
model submodule. The legacy 16 MB D435 mesh was copied at the project owner's
request and is tracked with an explicit provenance warning because its source
directory did not contain a license file.

Do not clean the old PX4 tree until the migrated default world and RoboCup
world have both passed runtime validation. The `OakD-Lite` and `x500_base`
changes remain legacy-only compatibility experiments and were not migrated.
