# NUC Bring-up Sequence

This branch exposes only the source frozen from the NUC. Archived `racing_*`
launches are not deployment inputs.

## 1. Inspect and enter the environment

```bash
./scripts/check_nuc_environment.sh
./scripts/start_ros2_container.sh
```

This reuses `ros2_humble_main` and the locally installed
`ros2:humble-desktopV1.0` image. It does not pull or rebuild ROS. The container
starts idle and its entrypoint sources only ROS 2 Humble. Build the root
workspace into a fresh, non-symlink stage:

```bash
./scripts/build_workspace.sh --test --stage /absolute/path/to/empty-stage
source /absolute/path/to/empty-stage/install/setup.bash
```

## 2. Disarmed checks

Confirm the D435 and PX4 interface independently before starting the combined
launch. Use stable device identities and keep the aircraft disarmed. The
expected flight topics include `/px4/imu`, both D435 infrared streams and the
PX4 `/fmu/out/*` topics checked by:

```bash
./scripts/check_hardware_topics.sh
```

## 3. Preserved NUC launch

The sole active composition entry point is:

```bash
ros2 launch uav_bringup hardware.launch.py \
  mission_profile:=hover \
  record_bag:=true
```

The byte-preserved launch starts the UDP Micro XRCE-DDS Agent by default on
port 8888, followed by the D435, bridges, OpenVINS and selected controller.
Override `start_xrce_agent:=false` when an externally managed Agent already
owns the port. Do not run the archived `racing-xrce-agent` service alongside
it.

The controller launch keeps automatic mission start disabled and does not
issue an arming command. After VIO health, RC takeover, emergency stop and PX4
failsafes are verified, the designated operator may explicitly call the
profile's start service and arm through the approved manual path. This
document does not authorize either action.

## 4. Validation boundary

Treat source verification, build, process startup, camera data, DDS telemetry,
propeller-free control checks and controlled flight as separate gates. Record
the Git revision, stage path, launch arguments, bag and ULog for every hardware
run. A passing host test or build does not establish live hardware success.
