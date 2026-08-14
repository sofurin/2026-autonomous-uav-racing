# D435 and PX4 IMU VIO

The active NUC stack uses `uav_controller/imu_bridge` to convert PX4 1.17
`SensorCombined` data from body FRD to ROS body FLU on `/px4/imu`. The D435
provides the stereo infrared images consumed by the byte-preserved OpenVINS
configuration under `src/open_vins/config/d435/`.

The expected image topics are
`/camera/realsense2_camera/infra1/image_rect_raw` and
`/camera/realsense2_camera/infra2/image_rect_raw`; the measured NUC baseline
was approximately 30 Hz for each image and 100 Hz for `/px4/imu`.

The only active combined launch is `uav_bringup/hardware.launch.py`. It starts
the camera, OpenVINS and bridges together, so it is not an input-only
calibration command. Keep the vehicle disarmed and use the dedicated scripts
in `scripts/calibration/` for capture and review. Check initialization,
covariance, drift, frames, latency and resets before allowing visual odometry
to influence PX4.
