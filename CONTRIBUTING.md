# Contributing

PARALLAX welcomes technical discussion, issue reports, and reproducibility
feedback. It is not released under an open-source license, so opening an issue
or suggesting a change does not grant permission to use, redistribute, or
commercially exploit the project. Discuss external code contributions and any
intended use with the project maintainer before submitting them.

Keep changes reproducible and hardware-safe.

- Never commit credentials, private keys, Wi-Fi settings, raw environmental
  recordings, camera media, ROS bags, generated clouds, or local calibration.
- Run tests and syntax checks locally before opening a change.
- Label hardware-dependent, experimental, and simulated behavior accurately.
- Do not enable servo output or alter network exposure as part of a routine
  documentation or frontend change.
- Keep device paths, usernames, and hostnames in local environment files or
  deployment documentation, never in shared source defaults.

For hardware changes, include wiring, safety limits, calibration status, and a
clear statement of what was and was not physically validated.

Any accepted contribution remains subject to the terms agreed with the
maintainer. Third-party code and assets retain their upstream licenses and
attribution requirements.
