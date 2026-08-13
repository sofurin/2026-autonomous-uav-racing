# Camera calibration

Store the selected competition camera's reviewed intrinsic and extrinsic calibration here. Do not commit a calibration copied from another physical camera.

The hardware adapter must publish the topic and frame contract in `config/topic_contract.yaml`. The simulator must expose the same names and compatible image encodings.

The selected Intel RealSense D435 has no IMU. OpenVINS therefore consumes the
flight controller IMU through `/px4/imu` and the two rectified infrared streams:

- `/camera/realsense2_camera/infra1/image_rect_raw`
- `/camera/realsense2_camera/infra2/image_rect_raw`

An approved OpenVINS directory must contain `estimator_config.yaml` plus the
referenced Kalibr IMU and IMU-camera chain files. The calibration files must use
the topics above. `d435_vio.launch.py` refuses to start OpenVINS unless
`calibration_approved:=true` is supplied explicitly and all three topics pass
validation.

Do not set `calibration_approved:=true` for example, copied, or factory-only
calibration. The required transform and time offset are between this physical
flight controller IMU and this physical D435 after both are rigidly installed.

## A0 AprilGrid

The printable target is
[`output/pdf/aprilgrid_6x6_a0_88mm.pdf`](../../../../output/pdf/aprilgrid_6x6_a0_88mm.pdf).
It is a vector ISO A0 page (841 x 1189 mm) containing a centered 6 x 6
`t36h11` AprilGrid generated with the official ETH Zurich Kalibr drawing code
at commit `1f60227442d25e36365ef5f72cd80b9666d73467`.

Nominal dimensions:

- black tag edge: 88.0 mm
- clear gap between adjacent black tag edges: 26.4 mm
- Kalibr spacing ratio: 26.4 / 88.0 = 0.3

Print the PDF at **100% / actual size** on matte A0 stock. Disable "fit to
page", borderless expansion, and any automatic scaling. Mount it flat on a
rigid board without stretching the paper.

After mounting, measure several horizontal and vertical tag edges and gaps with
a steel ruler or caliper. If the average printed dimensions differ from the
nominal values, update
[`aprilgrid_6x6_a0_88mm.yaml`](aprilgrid_6x6_a0_88mm.yaml):

```text
tagSize = measured black tag edge in metres
tagSpacing = measured clear gap / measured black tag edge
```

Do not calibrate with nominal YAML values until the physical print has been
measured.

The complete recording, conversion, Kalibr/Allan, validation and OpenVINS
staging procedure is documented in
[`docs/calibration-workflow.md`](../../../../docs/calibration-workflow.md).
