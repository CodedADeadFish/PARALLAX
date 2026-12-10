# Operating PARALLAX

## Stationary 2D mapping

Use the Workspace tab or run the project-scoped mapping helper. A session name
creates a map, metadata, pose-graph state, and raw recording under the selected
container storage root. Keep generated artifacts outside Git.

## Stationary swept capture

Review the servo supply, travel, horn alignment, mechanical clearance, and
operator stop procedure. Start with a small tilt range. A swept cloud based on
commanded pulse is provisional; it is not motion-compensated or encoder-backed.

## Saved sessions

The GUI's recordings browser lists maps, SLAM state, LiDAR/SLAM history, and
3D-cloud artifacts. The offline viewer accepts local PLY and LiDAR JSON files.
Raw MCAP, maps, logs, camera frames, and environmental scans are private data
and must not be committed.

## Synthetic examples

The files under `examples/synthetic/` are generated for documentation and
offline-viewer smoke tests. They must never be described as measured results.
