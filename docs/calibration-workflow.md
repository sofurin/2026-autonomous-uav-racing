# D435 + PX4 IMU calibration workflow

This workflow calibrates the physical D435 stereo pair and the physical PX4
IMU used by this aircraft. Factory or example values are useful only for
smoke tests; they must not be approved for flight.

All recording scripts are input-only. They require PX4 to report
`arming_state: 1` and never publish `/fmu/in/*`.

## What each dataset is for

| Dataset | Sensors | Motion | Recommended duration | Typical size |
| --- | --- | --- | ---: | ---: |
| Allan | `/px4/imu` only | Completely stationary | At least 3 h | About 0.3–0.5 GB at 100 Hz |
| Stereo | Two infrared images | Move board or camera smoothly | 1–3 min | About 1.5–4 GB |
| IMU-camera | IMU + two infrared images | Excite three rotation axes and translation | 1–3 min | About 1.5–4 GB |

The 5-minute bag at
`/home/zjutdeus/docker_ws/vio_bags/vio-static-20260726-225704`
is valid at approximately 100 Hz IMU and 30 Hz stereo. It is useful for
pipeline and short-term-noise checks, but is too short for a final Allan
variance result.

## 1. Start input topics

Inside `ros2_humble_main`:

```bash
cd /root/docker_ws/2026-autonomous-uav-racing
./scripts/build_workspace.sh --stage "$PWD/calibration-stage"
source calibration-stage/install/setup.bash
ros2 run uav_controller imu_bridge
```

Start the D435 driver separately with the verified infrared topic contract.
Keep the vehicle disarmed throughout calibration; do not use the combined
hardware launch for an input-only capture.

## 2. Record stationary IMU data

Place the aircraft on a rigid, vibration-isolated surface in a
temperature-stable room. Do not touch or move it during the recording.

```bash
export VIO_BAG_ROOT=/root/docker_ws/calibration-work/ros2
scripts/calibration/record_allan_imu_bag.sh
```

The default is 10,800 seconds (3 hours) and only `/px4/imu` is recorded.

## 3. Record AprilGrid data

Print and measure
`output/pdf/aprilgrid_6x6_a0_88mm.pdf` as described in the calibration
README. The camera must be rigidly mounted in its final flight orientation
before IMU-camera recording.

For stereo intrinsics/extrinsics, the aircraft may stay still while the board
is moved:

```bash
scripts/calibration/record_target_bag.sh stereo 120 \
  /root/docker_ws/calibration-work/ros2
```

For IMU-camera extrinsics and time offset, disconnect ESC/main-battery power
physically, retain only flight-controller/NUC/D435 power, then move the whole
rig smoothly:

```bash
export CALIBRATION_ESC_POWER_CONFIRMED_OFF=yes
scripts/calibration/record_target_bag.sh imu-camera 120 \
  /root/docker_ws/calibration-work/ros2
```

Keep the grid visible, avoid motion blur, cover image corners during stereo
recording, and excite all three rotation axes plus translation during the
IMU-camera recording.

## 4. Convert ROS2 bags to ROS1

Kalibr and `allan_variance_ros` run in ROS1 Noetic. The converter uses a
pinned `rosbags` environment and exports only standard message topics:

```bash
scripts/calibration/convert_ros2_to_ros1.sh allan \
  /root/docker_ws/calibration-work/ros2/allan-imu-TIMESTAMP \
  /root/docker_ws/calibration-work/allan-imu.bag

scripts/calibration/convert_ros2_to_ros1.sh stereo \
  /root/docker_ws/calibration-work/ros2/stereo-TIMESTAMP \
  /root/docker_ws/calibration-work/stereo.bag

scripts/calibration/convert_ros2_to_ros1.sh imu-camera \
  /root/docker_ws/calibration-work/ros2/imu-camera-TIMESTAMP \
  /root/docker_ws/calibration-work/imu-camera.bag
```

## 5. Build the isolated ROS1 tools

Run on the NUC host, not inside `ros2_humble_main`:

```bash
cd /home/zjutdeus/docker_ws/2026-autonomous-uav-racing
scripts/calibration/build_toolchain.sh
```

The image pins Kalibr and `allan_variance_ros` to reviewed commits.

## 6. Run Allan and Kalibr

Prepare one host directory containing bags plus reviewed Allan and Aprilgrid
YAML inputs. The former donor templates are preserved in
`archive/racing-donor-20260814`; they are not active deployment defaults.

Run Allan first:

```bash
scripts/calibration/run_allan.sh \
  /home/zjutdeus/docker_ws/calibration-work \
  allan-imu.bag px4_imu_allan.yaml
```

Run stereo calibration and then use its generated camchain file for dynamic
calibration:

```bash
scripts/calibration/run_kalibr.sh stereo \
  /home/zjutdeus/docker_ws/calibration-work \
  stereo.bag aprilgrid_6x6_a0_88mm.yaml 10

scripts/calibration/run_kalibr.sh imu-camera \
  /home/zjutdeus/docker_ws/calibration-work \
  imu-camera.bag camchain-stereo.yaml \
  allan-results/imu.yaml aprilgrid_6x6_a0_88mm.yaml
```

Replace `camchain-stereo.yaml` with the exact filename produced by Kalibr.

## 7. Validate and stage OpenVINS files

```bash
scripts/calibration/prepare_openvins.py \
  --imu /home/zjutdeus/docker_ws/calibration-work/allan-results/imu.yaml \
  --imucam /home/zjutdeus/docker_ws/calibration-work/camchain-imucam.yaml \
  --output-dir /home/zjutdeus/docker_ws/calibration-work/openvins-reviewed
```

The command checks topic names, resolution, transforms, D435 baseline, time
offset and IMU noise values. It generates `estimator_config.yaml`,
`kalibr_imu_chain.yaml`, `kalibr_imucam_chain.yaml` and a JSON report, but
does not approve them.

Before setting `calibration_approved:=true`, manually inspect the Kalibr PDFs:

- stereo reprojection errors should normally be below 0.2–0.5 pixels;
- IMU residuals and biases should remain within their 3-sigma bounds;
- timestamp interval plots should have no large gaps;
- estimated baseline, orientation and IMU-camera translation must agree with
  ruler measurements and the physical mounting;
- repeat calibration results should be consistent.

Only after this review, run OpenVINS while disarmed and validate stationary
drift, initialization, latency, resets and coordinate frames. Do not send its
output to PX4 during this stage.
