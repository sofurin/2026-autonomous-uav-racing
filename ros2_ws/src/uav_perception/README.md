# uav_perception

`uav_perception` contains one production obstacle-recognition node: the C++
`obs_detector`.
It detects a passable square obstacle frame from D435 depth images, publishes
camera-frame measurements, and never publishes PX4 commands.

## Pipeline

Depth image → sampled 3D projection → Euclidean clustering → obstacle-frame
geometry estimation → prior filtering (aspect ratio, facing direction) →
temporal tracking → passage guidance.

The 3D samples are internal data structures; no ROS `PointCloud2` stream is
required or published. Once the frame is confirmed, a target lock prevents hopping to scene
distractors (rear ring, supports) and the detector crops to an ROI with
relaxed parameters.

## Outputs

- `/perception/obs/pose`: confirmed frame pose in camera optical frame
- `/perception/obs/size`: measured frame width and height
- `/perception/obs/nominal_opening_size`: expected opening dimensions
- `/perception/obs/confidence`: detection confidence (0–1)
- `/perception/obs/valid`: true when at least one candidate exists
- `/perception/obs/guidance_error`: centering error (horizontal, vertical, forward distance)
- `/perception/obs/safe_half_clearance`: safe centering window half-width/height
- `/perception/obs/geometry_passable`: true when the airframe fits
- `/perception/obs/centered`: true when the UAV center is in the safe window
- `/perception/obs/guidance_valid`: true when guidance is reliable

## Handheld dataset recording

Keep the flight controller disarmed and run:

```bash
cd /root/docker_ws/uav
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch uav_perception handheld_record.launch.py
```

Carry the aircraft slowly.  Record three short 10–15 second views:

1. frame centred, then move from about 2.5 m to 0.8 m;
2. frame viewed from left/right and above/below;
3. negative scene without the frame (walls, doors, shelves and people).

Press `Ctrl+C` after each sequence.  A timestamped zstd-compressed bag is
created under `/root/docker_ws/uav/bags`.

## Running the detector

```bash
ros2 run uav_perception obs_detector --ros-args \
  --params-file /root/docker_ws/uav/src/uav_perception/config/obs_detector.yaml
```

Do not use the camera-relative pose as a PX4 NED setpoint.  A later
controller must transform the pose through the calibrated camera/body and
VIO/global transforms and apply independent flight-safety gates.
