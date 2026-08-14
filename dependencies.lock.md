# Dependency Baseline

[`dependencies.lock.yaml`](dependencies.lock.yaml) is the machine-readable
source of truth. [`dependencies.repos`](dependencies.repos) contains only the
Micro XRCE-DDS Agent needed by the optional recovery image. Normal NUC
integration reuses the deployed container and fetches neither ROS nor PX4.

| Component | Ownership | Locked revision |
| --- | --- | --- |
| PX4 Autopilot on the CUAV FMU-V6X | deployed firmware; source revision retained as evidence only | `v1.17.0` / `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` |
| Micro XRCE-DDS Agent | external and image-pinned | `155cfaaf8b7abac2e85d4a62d3649b09ace0be55` |
| `px4_msgs` | vendored from the NUC baseline | `86d8239e962f6939e05c3737784f60c02fa884db` |
| `px4_ros2_cpp` | vendored from the NUC baseline | `4a3370f084ac6f1ef001a4afa2b007845ffd0837` |
| OpenVINS | vendored NUC runtime packages | base `69488123ed9362dd44b6f28e7f4680abbff1442b` plus the listed NUC modifications |

The two PX4 ROS 2 packages are intentionally not fetched a second time into
`/opt`. Building a different underlay and then overlaying the NUC copies makes
message and ABI ownership ambiguous.

## Firmware evidence

Both retained PX4 ULogs identify the deployed firmware as PX4 `v1.17.0`, commit
`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, on `CUAV_FMU_V6X`. The ULog hashes,
release encoding and evidence limits are recorded in
[`docs/evidence/2026-08-08-px4-firmware.md`](docs/evidence/2026-08-08-px4-firmware.md).

This locks the combination that was actually present on the aircraft. It does
not turn the two short failed takeoffs into successful-flight evidence, and it
does not authorize a firmware or message update without a new compatibility
and propeller-off acceptance run.

## Container baseline

| Component | Pinned value |
| --- | --- |
| Deployed NUC container | `ros2_humble_main` |
| Deployed local image | `ros2:humble-desktopV1.0` / `sha256:fe50a0e175ecdeff9e8ad9f9e1b45138741f2b545649a477afba35337395041d` |
| Optional recovery base | `osrf/ros:humble-desktop@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128` |
| pymavlink | `2.4.49` |

The deployed container is the integration authority. The Dockerfile is only a
recovery candidate: its Ubuntu and ROS packages are named explicitly but are
not frozen to an archive snapshot date, so rebuilding it requires a separate
compatibility gate and must not silently replace the deployed image.
