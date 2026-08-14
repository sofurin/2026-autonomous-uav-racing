# Import map

The import is deliberately additive. It does not replace, reformat, or clean
the captured NUC files.

| Captured path | Unified-repository path | Policy |
| --- | --- | --- |
| `source/src/uav_bringup` | `src/uav_bringup` | exact copy; flight baseline |
| `source/src/uav_controller` | `src/uav_controller` | exact copy; flight baseline and mission candidates |
| `source/src/uav_perception` | `src/uav_perception` | exact copy; candidate obstacle perception |
| selected `source/src/open_vins` packages and D435 config | `src/open_vins` | exact vendored flight subset |
| `source/src/px4_msgs` | `src/px4_msgs` | exact NUC dependency revision |
| `source/src/px4-ros2-interface-lib/px4_ros2_cpp` | `src/px4-ros2-interface-lib/px4_ros2_cpp` | exact NUC dependency revision |
| captured donor and pre-success backups | `archive/racing-donor-20260814` and external archive | immutable history; absent from active branch |
| root README, dependency setup, OpenVINS patch/config, `.gitignore`, and `.gitmodules` | `provenance/nuc-root` | inert provenance only |

The full snapshot remains recoverable outside Git. OpenVINS datasets, upstream
documentation, evaluation data, and interface examples were not imported into
the product tree. They are recorded by `metadata/source-files.sha256`.

The former `.gitmodules` file is stored as `gitmodules.txt`; it must not be
activated. The NUC root contained broken gitlinks and independently checked-out
nested repositories, so submodule initialization is not a valid recovery path.

Executable bits that were lost during the cross-platform archive extraction
were restored from a fresh read-only NUC mode inventory before the Git import.
