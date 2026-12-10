# Release limitations

This snapshot documents a working software architecture and a partially
validated hardware platform. It does not claim that every path is currently
validated.

- The swept cloud is stationary and uses commanded servo pulse as a provisional
  angle.
- No absolute rotary encoder is present.
- BMI160 acquisition, mounting offsets, calibration, and synchronization need
  physical validation for each assembly.
- Camera projection primitives do not provide visual odometry or metric scale.
- Localization and persistent mapping are experimental and disabled by default.
- Continuous mobile 3D SLAM and RGB mapping remain future work.
- Hardware, Docker, and network behavior cannot be fully tested on a Mac-only
  checkout.
