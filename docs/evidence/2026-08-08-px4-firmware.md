# PX4 firmware identity from retained ULogs

## Evidence

The two ULogs were copied read-only from
`/home/zjutdeus/docker_ws/flight_logs/` on the NUC and retained outside Git in
the local baseline archive.

| ULog | SHA-256 |
| --- | --- |
| `px4-log-138.ulg` | `3dee1069ce679929f3507a489868a33b3b1e9a71233dfd1651cf0a30606ae05a` |
| `px4-log-139.ulg` | `47b0b8af3053650d578e5358032c08f80a383f23b8cff248b7491a2cc2247564` |

Both files contain the same ULog information fields:

```text
ver_sw=d6f12ad1c4f70ad3230afd7d86e971421e02fef4
ver_sw_release=0x011100ff
ver_sw_branch=stable
ver_hw=CUAV_FMU_V6X
ver_hw_subtype=V6X001
sys_os_ver=fb2fadf6f599c1406f052db013efd00a2518e72c
```

The PX4 release encoding resolves to `v1.17.0`, whose official Git tag points
to the same `d6f12ad` commit.

## Boundary of the evidence

These logs prove the firmware and board identity used for the two recorded
attempts. They also contain real takeoff detection, but both attempts lost
external-vision fusion within seconds and entered failsafe landing. Therefore
they do not prove stable hover, task completion, or current flight readiness.

The repository preserves the NUC's actual `px4_msgs` and `px4_ros2_cpp`
revisions alongside this firmware identity. Any change to the three-way
combination requires a fresh message-compatibility check, disarmed DDS test and
staged flight acceptance.

## Authoritative source

- PX4 `v1.17.0` release: <https://github.com/PX4/PX4-Autopilot/releases/tag/v1.17.0>
- PX4 commit: <https://github.com/PX4/PX4-Autopilot/commit/d6f12ad1c4f70ad3230afd7d86e971421e02fef4>
