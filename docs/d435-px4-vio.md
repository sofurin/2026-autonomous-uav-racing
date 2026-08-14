# D435 and PX4 IMU VIO

The D435 supplies synchronized stereo infrared images and depth. It does not
contain an IMU, so `racing_camera/px4_imu_bridge` converts the PX4 1.17
`SensorCombined` stream from body FRD to ROS body FLU and publishes
`sensor_msgs/Imu` on `/px4/imu`. This implementation preserves the verified
legacy bridge contract; canonical hardware acceptance is tracked separately.

The bridge rejects:

- invalid or non-finite measurements;
- clipped accelerometer or gyroscope samples;
- accelerometer/gyroscope skew above 2 ms;
- PX4/ROS clock offset above 100 ms.

## Safe input-only check

Keep the vehicle disarmed. This command starts the D435 and IMU conversion but
does not start OpenVINS or publish any PX4 input:

```bash
ros2 launch racing_camera d435_vio.launch.py start_openvins:=false
```

The expected rates on the verified NUC are approximately 30 Hz for each
infrared image and 100 Hz for `/px4/imu`. The verified image topics are
`/camera/realsense2_camera/infra1/image_rect_raw` and
`/camera/realsense2_camera/infra2/image_rect_raw`.

## Calibrated OpenVINS start

After Kalibr produces reviewed IMU noise, stereo intrinsic/extrinsic,
IMU-camera transform, and time-offset files:

```bash
ros2 launch racing_camera d435_vio.launch.py \
  start_openvins:=true \
  calibration_approved:=true \
  openvins_config_path:=/absolute/path/estimator_config.yaml
```

OpenVINS output must be checked for initialization, covariance, drift,
coordinate frame, latency, and reset behavior before any estimator input is
sent to PX4. This launch file intentionally does not publish `/fmu/in/*`.
