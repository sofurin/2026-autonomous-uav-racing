# Camera calibration

Store the selected competition camera's reviewed intrinsic and extrinsic calibration here. Do not commit a calibration copied from another physical camera.

The hardware adapter must publish the topic and frame contract in `config/topic_contract.yaml`. The simulator must expose the same names and compatible image encodings.

The selected Intel RealSense D435 has no IMU. OpenVINS therefore consumes the
flight controller IMU through `/vio/imu` and the two rectified infrared streams:

- `/camera/camera/infra1/image_rect_raw`
- `/camera/camera/infra2/image_rect_raw`

An approved OpenVINS directory must contain `estimator_config.yaml` plus the
referenced Kalibr IMU and IMU-camera chain files. The calibration files must use
the topics above. `d435_vio.launch.py` refuses to start OpenVINS unless
`calibration_approved:=true` is supplied explicitly and all three topics pass
validation.

Do not set `calibration_approved:=true` for example, copied, or factory-only
calibration. The required transform and time offset are between this physical
flight controller IMU and this physical D435 after both are rigidly installed.
