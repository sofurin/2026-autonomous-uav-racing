# NUC ROS 2 Environment

The deployed `ros2_humble_main` container and local
`ros2:humble-desktopV1.0` image are the NUC integration baseline. Reuse them;
do not rebuild an official ROS image during ordinary repository integration.

```bash
./scripts/start_ros2_container.sh
```

The script starts the existing idle container when needed and enters it. Inside
that container, build the root workspace with:

```bash
./scripts/build_workspace.sh --test
```

The entrypoint sources only `/opt/ros/humble/setup.bash`. It deliberately does
not source a project install, because every deployment build uses a fresh,
non-symlink isolated install that can be rolled back as a unit.

The container does not launch ROS nodes or arm the vehicle automatically.
Hardware access, calibration, network identity and secrets remain host/runtime
inputs. Build success is not evidence of camera, DDS, controller or flight
success.

`docker/Dockerfile` and `compose.yaml` remain an optional recovery path for a
machine that has lost the deployed image. That path downloads a pinned official
base and must pass the full compatibility gates before use on the aircraft:

```bash
cp .env.example .env
./scripts/environment.sh nuc build
```
