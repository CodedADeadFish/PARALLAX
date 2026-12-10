# PARALLAX

### Expanding 2D LiDAR into 3D spatial mapping

PARALLAX is a portable, low-cost spatial-mapping platform that expands a
planar RPLIDAR A1 through mechanical scanning, embedded control, sensor-fusion
interfaces, and real-time web visualization. It was developed as a graduate
engineering and technology design project at the University of Washington.

The project is an engineering platform rather than a claim that a 2D sensor
becomes a fully calibrated commercial 3D LiDAR. The current stable
demonstration is stationary or carefully supervised mapping. Mobile,
motion-compensated 3D SLAM remains future work.

## Why PARALLAX?

Commercial 3D LiDAR is powerful but expensive and often difficult to adapt to
small robots or teaching platforms. PARALLAX explores a more accessible path:
reuse a conventional 2D scanner, add a controlled tilt axis, retain the raw
sensor streams, and make every reconstruction step inspectable and replayable.
The interfaces are intended to support future robots, autonomous navigation,
environmental mapping, and camera-assisted spatial perception.

## Current capabilities

| Capability | Status |
| --- | --- |
| RPLIDAR A1 acquisition and live 2D view | Implemented; hardware validation is environment-dependent |
| 2D SLAM with map and pose-graph artifacts | Implemented; stationary validation path |
| Servo-controlled stationary tilt sweep | Implemented in the control path; final hardware limits must be checked |
| Provisional swept 3D point cloud | Implemented from scan timing and commanded tilt; not encoder- or motion-compensated |
| Teensy 4.1 serial bridge and servo protocol | Implemented; physical telemetry depends on connected firmware and sensors |
| BMI160 carriage/base interfaces | Experimental dual-bus path; calibration and physical validation remain open |
| Camera stream, sparse capture, calibration, and projection primitives | Optional and partially validated |
| Platform localization and persistent voxel mapping | Experimental and disabled by default |
| Mac/browser GUI, offline viewer, recordings browser, Foxglove bridge | Implemented |
| Mobile 3D SLAM, RGB reconstruction, absolute encoder fusion | Planned |

Experimental features are labeled in the documentation and should not be
presented as validated mobile autonomy.

## Hardware architecture

| Component | Configuration |
| --- | --- |
| LiDAR | SLAMTEC RPLIDAR A1 through a USB serial adapter |
| Compute | Raspberry Pi 4, ARM64 Linux host |
| Embedded controller | Teensy 4.1 over USB serial at 115200 baud |
| Tilt actuator | DSServo 35 kg-class servo; PWM on Teensy pin 9; external supply and shared ground |
| Carriage IMU | BMI160 on `Wire`, SDA 18 / SCL 19, 3.3 V and GND; expected address 0x68/0x69 |
| Base IMU | BMI160 support on `Wire1`, SDA 17 / SCL 16, 3.3 V and GND; physical connection optional |
| Camera | Optional fixed forward-facing camera on the stationary base |

Before enabling servo output, verify travel, horn alignment, pulse limits,
external power, mechanical clearance, and an operator stop procedure.
Commanded pulse is currently a provisional angle estimate; an absolute rotary
encoder is not included.

## Data flow

```mermaid
flowchart LR
  L[RPLIDAR A1] --> P[Raspberry Pi acquisition host]
  T[Teensy 4.1<br/>servo + IMUs] -->|USB serial| P
  C[Optional camera] --> P
  P --> R[ROS 2 / SLAM / recorder]
  P --> W[Loopback services]
  W -->|SSH tunnel| M[Mac browser GUI / Foxglove]
  R --> A[(Private session artifacts)]
```

The primary path is `RPLIDAR → /scan → SLAM or recorder → map/MCAP artifacts →
tunneled GUI`. The supervised sweep adds timestamped servo and IMU records and
reconstructs a provisional cloud. Camera and localization modules are
optional and do not replace LiDAR/SLAM as the metric source.

## Software architecture

- `config/`: scan control, Teensy communication, transforms, camera
  calibration/projection, localization, persistent mapping, and artifact API.
- `docker/`: ARM64 ROS 2 Jazzy image and project-scoped Compose profiles.
- `teensy/`: canonical PlatformIO firmware, reusable sensor libraries, and
  isolated test profiles.
- `gui/`: static browser application with PARALLAX branding, live 2D/3D views,
  recording history, camera status, and offline viewers.
- `scripts/`: preflight, tunnel, startup, recording, replay, and calibration.
- `tests/`: dependency-light Python regression tests.
- `examples/synthetic/`: non-measured data for trying the offline viewer.

Coordinate frames are documented in [`docs/coordinate-frames.md`](docs/coordinate-frames.md).

## Installation

1. Copy this repository to the Pi and review `.env.example`; keep `.env`
   untracked.
2. Install Docker and Compose using your operating system's documented
   procedure. The optional installer in `scripts/install_docker_pi.sh` is
   separately review-gated.
3. Create stable `/dev/lidar` and `/dev/teensy` aliases, or set
   `LIDAR_HOST_DEVICE` and `TEENSY_HOST_DEVICE` to reviewed paths.
4. Validate the setup without starting hardware:

   ```bash
   ./scripts/pi_preflight.sh
   docker compose -f docker/compose.yaml config
   docker compose -f docker/compose.yaml build
   ```

The Mac needs Python 3, a browser, and the dedicated SSH key for the private
deployment. ROS 2 is not required for the browser GUI.

## Firmware

The canonical Teensy source is `teensy/src/main.cpp` and the PlatformIO
project is `teensy/platformio.ini`:

```bash
cd teensy
pio run
```

The manual-upload sketch in `teensy/manual_upload_last_working/` is a recovery
reference. Do not flash hardware as part of repository preparation.

## Running the system

Use a private LAN, direct Ethernet, or a Mac hotspot. Keep services on
loopback and use the SSH tunnel for remote viewing:

```bash
export LIDAR_PI_SSH_HOST="<pi-user>@<pi-host>"
export LIDAR_PI_SSH_KEY="/absolute/path/to/the/dedicated-key"
./scripts/serve_gui_tunneled.sh
```

Open <http://127.0.0.1:8080>. The launcher forwards rosbridge, artifacts,
Foxglove, and the optional camera locally. The browser controls scans and
recordings, but the Pi remains the authoritative storage host.

Start with servo commands disabled:

```bash
SERVO_COMMANDS=0 CAMERA_ENABLED=0 ./scripts/run_control_plane.sh
```

Enable servo output only after reviewing the hardware and clearance. See
[`docs/installation.md`](docs/installation.md), [`docs/usage.md`](docs/usage.md),
[`docs/networking.md`](docs/networking.md), and [`docs/3d-sweeps.md`](docs/3d-sweeps.md).

## Offline demonstration

No private scan or camera recording is included. Start the local viewer:

```bash
./scripts/serve_gui_offline.sh
```

Open <http://127.0.0.1:8088/?offline=1> and choose synthetic JSON or PLY data
from `examples/synthetic/`. These files are generated demonstrations, not
measured experimental results.

## Engineering challenges

PARALLAX combines 2D scanning geometry, a mechanical tilt axis, serial timing,
coordinate frames, containerized ROS 2, browser visualization, and optional
camera/IMU streams. The main risks are servo backlash, unknown absolute angle,
timestamp alignment, carriage acceleration, and the difference between a
visually plausible cloud and a metric map. Raw recordings, status topics,
calibration templates, and explicit feature labels keep those risks visible.

## Limitations and future work

- The swept cloud is a stationary, provisional reconstruction.
- BMI160 and camera paths require physical calibration and validation.
- Platform localization is experimental; `slam_toolbox` remains authoritative.
- No absolute rotary encoder is present.
- Mobile motion-compensated 3D SLAM and RGB point-cloud coloring are future work.
- Hardware tests require the physical platform.

See [`docs/limitations.md`](docs/limitations.md) and
[`docs/digital-twin-feasibility.md`](docs/digital-twin-feasibility.md).

## Copyright and usage

PARALLAX is publicly viewable, but the original PARALLAX software, firmware,
documentation, and branding are not released under an open-source license.
Copyright and other rights in those original materials are reserved. No
general permission is granted to use, modify, redistribute, or commercially
exploit them without prior written permission, except as permitted by
applicable law or GitHub's Terms of Service.

For permission covering personal, educational, research, or commercial use,
contact the project maintainer. This notice does not claim ownership of
third-party code, upstream components, independently contributed material, or
assets whose rights are held by someone else. Those materials remain subject
to their own terms; see [`COPYRIGHT.md`](COPYRIGHT.md) and
[`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

The repository intentionally omits private deployment details, raw environmental
recordings, credentials, and unrelated development material.
