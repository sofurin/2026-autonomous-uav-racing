# Bring-up Sequence

This sequence separates environment readiness from real hardware success.

## 1. Inspect the host

```bash
./scripts/check_nuc_environment.sh
```

Confirm the intended camera and flight controller appear by stable device identity. Do not rely on a changing `/dev/ttyUSB0` number when `/dev/serial/by-id` is available.

## 2. Start the ROS 2 container

For the reproducible NUC profile:

```bash
./scripts/environment.sh nuc up
./scripts/environment.sh nuc shell
```

The service starts idle. This is intentional: entering the environment must not
arm, launch Offboard control or claim the camera automatically.

During migration only, the legacy local-image launcher remains available:

```bash
./scripts/start_ros2_container.sh
```

Inside the container, verify:

```bash
echo "$ROS_DOMAIN_ID"
source /opt/ros/humble/setup.bash
ros2 node list
```

Build the checked-out project with the same command used by developers:

```bash
./scripts/build_workspace.sh --test
```

An empty node list is valid before applications start. A traceback caused by an empty `ROS_DOMAIN_ID` is not valid.

## 3. Start the selected camera driver

The Intel RealSense D435 driver and OpenVINS input launch are available through
`racing_camera/d435_vio.launch.py`. The hardware launch still permits camera
startup to be disabled so flight-controller transport can be validated
independently. Camera verification must include image timestamps, frame IDs,
resolution, frame rate and exposure behavior—not only USB enumeration.

The stage-0 hardware topic contract is `/px4/imu` plus the two rectified
infrared streams under `/camera/realsense2_camera/infra1` and
`/camera/realsense2_camera/infra2`.

## 4. Start the PX4 bridge

The hardware launch supports either UDP over Ethernet or a dedicated serial
port. Both transports use PX4's uXRCE-DDS client and the Micro XRCE-DDS Agent;
they are alternatives, so start only one Agent.

### Ethernet / UDP

Assign static addresses to the PX4 Ethernet interface and the computer's wired
interface on the same subnet. Configure `UXRCE_DDS_CFG=Ethernet`,
`UXRCE_DDS_PRT=8888`, and set `UXRCE_DDS_AG_IP` to the computer's wired
address encoded as a signed 32-bit integer. PX4's
`Tools/convert_ip.py <address>` prints that integer. Record the board-specific
Ethernet address and netmask parameters alongside these common DDS settings.

On native Ubuntu, or WSL with mirrored networking and an inbound UDP firewall
rule, start the Agent with:

```bash
ros2 launch racing_bringup hardware.launch.py \
  start_xrce_agent:=true \
  xrce_transport:=udp4 \
  xrce_agent_port:=8888
```

The Agent listens on all IPv4 interfaces. PX4 must be configured with the
computer's reachable wired-interface address, not `127.0.0.1`. With default
WSL2 NAT, an Ethernet-connected PX4 generally cannot initiate UDP traffic
directly to the private WSL address; use WSL mirrored networking or native
Ubuntu.

On the competition NUC, `low_hover.launch.py` owns this UDP Agent by default:

```bash
ros2 launch racing_bringup low_hover.launch.py
```

Do not enable `racing-xrce-agent.service` at the same time. The Agent is
restarted only while the launch is alive and exits with the launch.

### Serial

Configure PX4 to run uXRCE-DDS on the dedicated companion-computer serial port.
For TELEM2 this normally means `UXRCE_DDS_CFG=TELEM2` and
`SER_TEL2_BAUD=921600`; confirm that another protocol is not assigned to the
same port.

On the NUC host, copy `.env.example` to the untracked `.env` and set the
flight controller's stable identity:

```bash
PX4_SERIAL_DEVICE=/dev/serial/by-id/<actual-flight-controller-or-adapter>
PX4_SERIAL_BAUD=921600
```

Start only the description and serial XRCE Agent:

```bash
ros2 launch racing_bringup hardware.launch.py \
  start_xrce_agent:=true
```

The launch rejects `/dev/ttyACM0` and `/dev/ttyUSB0`; use
`/dev/serial/by-id/...` so reconnecting another USB device cannot silently
change the flight-controller target.

Verify that PX4 topics appear:

```bash
./scripts/check_hardware_topics.sh
```

## 5. Start autonomy nodes

### Current competition NUC compatibility entry point

Until OpenVINS and `px4_ros2_cpp` have been moved into the pinned NUC image,
use the repository wrapper on the competition NUC instead of manually sourcing
workspaces. It preserves the underlay used by the validated flights and refuses
to run when `px4_msgs` and `px4_ros2_cpp` resolve to incompatible prefixes:

```bash
./scripts/nuc_race.sh build
./scripts/nuc_race.sh start
./scripts/nuc_race.sh status
```

`start` launches the four-gate stack in `standby`; it never calls the mission
start service and never arms PX4. After `status` reports healthy VIO, a passing
PX4 preflight check, no failsafe, and a valid manual-control signal, the operator
may explicitly request the mission transition:

```bash
./scripts/nuc_race.sh trigger
```

To shut down, call:

```bash
./scripts/nuc_race.sh stop
```

`stop` requests mission abort first. If PX4 is armed or its arming state cannot
be read, the wrapper deliberately leaves the launch alive; call `stop` again
only after the aircraft has landed and PX4 reports disarmed.

The real-aircraft control node is also opt-in. The following starts it in
standby but does not permit a mission start or automatic arming:

```bash
ros2 launch racing_bringup hardware.launch.py \
  start_xrce_agent:=true \
  start_offboard_controller:=true
```

After a valid PX4 local position, RC takeover, emergency stop and loss actions
have been verified, mission start can be enabled:

```bash
ros2 launch racing_bringup hardware.launch.py \
  start_xrce_agent:=true \
  start_offboard_controller:=true \
  allow_mission_start:=true
```

This hardware launch always forces `allow_arming_command=false` and
`auto_start=false`. The operator must explicitly call
`/offboard_mission/start` and arm through the approved manual path.

Bring up perception, localization, mission and trajectory components in that
order. Before publishing vehicle commands, confirm:

- coordinate frames and timestamp source
- PX4 message compatibility and QoS
- offboard heartbeat rate
- manual takeover and emergency stop behavior
- safe behavior when camera, ROS 2 or NUC communication is lost

## 6. Stage hardware validation

Treat these as separate gates:

1. source builds
2. ROS 2 nodes start
3. camera data is valid
4. DDS Agent connects to PX4
5. telemetry is received
6. the controller remains in standby by default
7. manual mission start reaches `wait_for_position` without arming
8. commands are accepted while disarmed
9. propeller-free actuator direction test passes
10. controlled low-altitude flight test passes
