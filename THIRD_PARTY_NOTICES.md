# Third-party notices

This document records third-party components that are bundled or referenced by
the public PARALLAX software. Components downloaded by Docker, ROS, or
PlatformIO at install/build time are identified separately from files bundled
in this repository. Their upstream license terms continue to apply to any
binary or source distribution.

## Bundled browser library

### roslibjs 1.4.1

- **Use:** `gui/roslib.min.js` browser ROS client.
- **Version evidence:** the bundled file identifies itself as ROSLIB revision
  `1.4.1`.
- **Upstream:** <https://github.com/RobotWebTools/roslibjs/tree/1.4.1>
- **License:** BSD 3-Clause-style license; the exact text is retained in
  [`third_party/licenses/roslibjs-1.4.1-BSD.txt`](third_party/licenses/roslibjs-1.4.1-BSD.txt).

The copyright notice and disclaimer must remain with redistributions of this
library.

## Referenced firmware libraries

### Adafruit BNO08x

- **Use:** optional PlatformIO BNO085 firmware profile in
  `teensy/platformio.ini`; not required by the default BMI160 build.
- **Version:** the project declares `^1.2.5`; the isolated validation build
  resolved Adafruit BNO08x `1.2.7`.
- **Source:** <https://github.com/adafruit/Adafruit_BNO08x>
- **License:** Adafruit BSD 3-Clause-style license; exact text is retained in
  [`third_party/licenses/Adafruit-BNO08x-BSD.txt`](third_party/licenses/Adafruit-BNO08x-BSD.txt).

The same validation build downloaded these transitive dependencies; they are
not bundled here:

- **Adafruit BusIO 1.17.4** — MIT; <https://github.com/adafruit/Adafruit_BusIO/blob/master/LICENSE>.
- **Adafruit Unified Sensor 1.1.15** — Apache-2.0;
  <https://github.com/adafruit/Adafruit_Sensor/blob/master/LICENSE>.

Preserve their upstream notices if firmware binaries are redistributed.

## ROS 2 and robotics packages

The Docker image downloads ROS 2 Jazzy packages from the official ROS package
repositories at build time. No ROS package source is copied into this
repository. The package families below are the relevant runtime dependencies;
the exact patch versions are determined by the selected ROS image and apt
metadata at build time.

| Component | Use | License | Source / notice |
| --- | --- | --- | --- |
| `rplidar_ros` | RPLIDAR A1 ROS driver | BSD | [ROS package index](https://index.ros.org/p/rplidar_ros/) |
| `slam_toolbox` | 2D SLAM and pose graph | LGPL-2.1 | [ROS package index](https://index.ros.org/p/slam_toolbox/), [upstream license](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/LICENSE) |
| `rosbridge_suite` | WebSocket/JSON ROS bridge | BSD | [ROS package index](https://index.ros.org/p/rosbridge_suite/) |
| `foxglove_bridge` | Foxglove WebSocket bridge | MIT | [ROS package index](https://index.ros.org/p/foxglove_bridge/) |
| `rosbag2_storage_mcap` | MCAP rosbag storage plugin | Apache-2.0 | [ROS package index](https://index.ros.org/p/rosbag2_storage_mcap/) |

These packages may bring additional transitive dependencies. The ROS package
metadata and the installed container package manifests are authoritative for a
specific build. If a binary image is redistributed, include the notices
provided by that image's package manager.

## Fonts, images, and branding

No external font package or stock image is required by the current web
application. The production PARALLAX logos, icons, and animation stylesheet
are stored under `gui/assets/` and are retained as project-provided assets.
Source and reference-only design material is not part of the publication tree.

## Original project terms

PARALLAX itself is not released under an open-source license. See
[`COPYRIGHT.md`](COPYRIGHT.md) for the project usage terms. That restriction
does not override the licenses of the third-party components listed above.
