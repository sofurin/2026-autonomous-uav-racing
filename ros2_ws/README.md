# ROS 2 workspace

The default workspace profile follows the source actually present on the NUC.

Active NUC dependency closure:

- `px4_msgs`
- `px4_ros2_cpp`
- `ov_core`, `ov_init`, `ov_msckf`
- `uav_perception`
- `uav_controller`
- `uav_bringup`

Build it from the repository root:

```bash
./scripts/build_workspace.sh --test
```

The script creates a new isolated prefix, verifies the protected flight files,
removes inherited ROS overlays and checks every package prefix after the build.
It never sources the live NUC `/uav/install` or a second `/opt/px4_msgs` tree.

The `racing_*` packages remain in this repository for donor code and
simulation. They are excluded from the default NUC profile and can be built
only by explicit request:

```bash
./scripts/build_workspace.sh --profile donor --test
```

Do not run both controller generations against real PX4. A hardware launch
must have exactly one publisher owner for `/fmu/in/*`.
