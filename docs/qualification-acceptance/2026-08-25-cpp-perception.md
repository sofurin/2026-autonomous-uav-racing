# C++ perception backend acceptance

## Scope

This acceptance compares the Python and C++ square/circle gate perception
backends against the retained D435 recording:

`/root/docker_ws/ring_bags/ring-d435-20260810-163059`

Both implementations publish the existing `/perception/square_gate/*`
contract. No mission-controller safety threshold or gate geometry threshold was
relaxed for this comparison.

## Exploratory wall-window results

| Backend | Processing limit | Wall replay window | Processed frames | Detections | Reported mean processing latency |
| --- | ---: | ---: | ---: | ---: | ---: |
| Python | 10 Hz | 50 s | 150 | 44 | 204.3 ms |
| C++ | 10 Hz | 50 s | 200 | 66 | 75.9 ms |
| C++ | 15 Hz | 50 s | 225 | 44 | 65.9 ms |

The 15 Hz C++ run sustained approximately 9.8 processed frames per second
after rosbag decompression startup. The 10 Hz comparison also produced more
detections than Python in the same wall window.

The absolute detection totals from the two C++ rows are not directly
comparable because rosbag decompression startup differed (about 22 s versus
26.6 s), changing how much recorded sensor time was played inside the 50 s wall
window.

## Fixed recorded-time acceptance

The final acceptance started its 30-second timer only after rosbag opened the
database for playback. It recorded every `valid` output from each backend, so
the decompression delay is excluded and both nodes see the same beginning of
the sensor recording.

| Backend | Recorded output span | Outputs | Valid outputs | First valid | Maximum interval between valid outputs | Final reported mean latency |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Python, 10 Hz limit | 29.455 s | 148 | 42 | 17.230 s | 0.404 s | 201.3 ms |
| C++, 15 Hz limit | 30.093 s | 276 | 98 | 17.222 s | 0.223 s | 79.1 ms |

The target first appears at effectively the same recorded time for both
backends. After acquisition, neither backend has an internal run of invalid
outputs; C++ shortens the worst interval between valid observations by about
45 percent. Its recorded output rate is approximately 9.2 Hz and its mean
latency is below 120 ms. This satisfies the migration performance and
no-regression gates without changing geometry thresholds.

## Recovered flight-segment acceptance

The partial-frame detector and subsequent performance work were replayed on
the same 80-second window (165 seconds from the beginning) of the recovered
2026-08-28 multi-gate flight bag. Playback was at recorded speed on the NUC;
only depth decompression, the C++ detector, and an output recorder ran. No
flight-control, Offboard, XRCE, or hardware process was started.

| Revision | Output rate | Valid poses | Guidance-valid | Rectangle / circle | P50 / P95 processing | Maximum pose gap |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `103dc0f`, partial frame baseline | 11.31 Hz | 582 | 303 | 570 / 12 | 66.4 / 176.4 ms | 1.266 s |
| `54edb7b`, optimized | 16.32 Hz | 695 | 491 | 684 / 11 | 44.2 / 131.2 ms | 0.963 s |

Stage timing before the shared lookahead change attributed the 71.7 ms mean
to point-cloud conversion (1.1 ms), clustering (33.8 ms), square geometry
(18.6 ms), ring geometry (2.2 ms), and other work (16.0 ms). The tail cost was
not the circle fit; it was a second full-frame point-cloud and clustering pass
on lookahead frames. Sharing one full-frame pass for both shapes reduced mean
clustering cost to 21.6 ms while preserving the locked square ROI on ordinary
frames. Geometry and mission safety thresholds were not relaxed.

## Live no-arm camera smoke test

On 2026-08-28 the NUC ran only the D435 driver and C++ detector in an isolated
ROS domain. PX4, XRCE, Offboard, OpenVINS, the IMU bridge, point-cloud output,
and the mission controller were not started. The D435 published 848 x 480
depth frames at 29.98 Hz; the detector published at 24.42 Hz with 40.0 ms P50,
43.0 ms P95, and 44.5 ms maximum processing latency. Neither process logged an
error. Stage means were 0.6 ms for point-cloud conversion, 8.7 ms for
clustering, 12.8 ms for square geometry, 1.3 ms for ring geometry, and 16.7 ms
for decode and other work.

The uncontrolled camera scene produced candidates in 376 of 700 processed
frames. That confirms live topic and detector operation only; it is not an
accuracy measurement because the scene was not annotated and the presence of
a competition gate was not controlled.

## Contract and regression verification

- Both square and circle channels remain active when the expected shape is
  unknown.
- Circle extraction always uses the full depth frame; square tracking may use a
  locked region of interest.
- Expected-shape and target-epoch changes reset the tracker and target lock.
- The launch file exposes `perception_backend:=python|cpp`; C++ is the default
  and Python remains an explicit rollback.
- The C++ launch rate is 30 Hz while the shared geometry configuration remains
  unchanged.
- ROS regression: 250 tests, 0 errors, 0 failures, 0 skipped.
- Current five-package regression: 213 tests, 0 errors, 0 failures, 0 skipped
  (`racing_planning`, both perception backends, PX4 control, and bringup).

## Remaining qualification boundary

This is software and recorded-data acceptance, not proof of an armed flight.
Before competition-speed use, perform a restrained live depth/pose smoke test,
then a manually supervised low-speed multi-gate flight with the existing RC
emergency stop and landing paths available.
