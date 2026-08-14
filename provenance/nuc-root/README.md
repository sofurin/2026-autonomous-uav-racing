# UAV ROS 2 workspace

ROS 2 Humble workspace for PX4 offboard flight, OpenVINS localization and
depth-image obstacle-frame recognition.

## Packages

- `uav_bringup`: the real-aircraft launch entry point.
- `uav_controller`: PX4 bridges, VIO safety gates and mission state machines.
- `uav_perception`: the C++ `obs_detector` and offline handheld recorder.
- `open_vins`, `px4_msgs`, `px4-ros2-interface-lib`: pinned Git submodules.

The production perception interface uses `/perception/obs/*`. It consumes a
depth image and `CameraInfo`; no ROS `PointCloud2` stream or Python detector is
required.

## Checkout and build

```bash
git clone --recurse-submodules git@github.com:dofarifa/Unmanned-Aerial-Vehicle.git uav
cd uav
./scripts/setup_dependencies.sh
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`setup_dependencies.sh` applies the small project-specific OpenVINS patch and
installs the calibrated D435 configuration into the submodule before building.

## Launch

```bash
ros2 launch uav_bringup hardware.launch.py
```

The `obs_crossing` profile enables the obstacle detector automatically:

```bash
ros2 launch uav_bringup hardware.launch.py \
  mission_profile:=obs_crossing takeoff_altitude_m:=1.5 record_bag:=true
```

For a hover test, start the stack while disarmed, wait for VIO/PX4 health,
then start the guarded mission before arming:

```bash
ros2 service call /hover_flight/start std_srvs/srv/Trigger
ros2 topic echo /hover_flight/state
```

Keep the aircraft disarmed for handheld perception data collection:

```bash
ros2 launch uav_perception handheld_record.launch.py
```

Build outputs, logs, flight bags and local backups are intentionally excluded
from Git.
