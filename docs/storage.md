# PARALLAX recording storage

The Pi/container is the recorder. The Mac GUI only sends commands and reads
the read-only artifact API; it does not save scan data into the Mac project
checkout automatically.

## Default location

The default Pi-side root is `/workspace`. Docker maps these paths to the
project checkout on the Pi:

| Artifact | Container path | Pi project path |
| --- | --- | --- |
| Occupancy maps, YAML, pose graphs, clouds | `/workspace/maps/` | `maps/` |
| MCAP sensor recordings | `/workspace/bags/<session>/` | `bags/<session>/` |
| Driver, SLAM, bridge, and session logs | `/workspace/logs/` | `logs/` |

Open Settings → Run storage to see the active paths. The Workspace scan card
also repeats the map and bag destination before a run starts. Previous
recordings shows the storage root beneath each session folder.

## Choosing a destination for the next run

Enter a Pi/container path in **Pi save root for the next run**. The path must
be absolute, contain no spaces, be writable by the Docker process, and be
inside an allowed storage root. The included portable profile is
`/workspace/recordings`; it is bind-mounted to the project `recordings/`
directory and is ignored by Git so generated data stays private.

Each run creates `maps/`, `bags/`, and `logs/` below the selected root. The
selection is remembered in the browser and is sent with the next map or sweep
start command. It does not move existing sessions.

For a different physical Pi directory, add a bind mount in
`docker/compose.yaml`, include the corresponding container path in
`PARALLAX_ALLOWED_ROOTS` and `PARALLAX_STORAGE_ROOTS`, then restart the
control plane. The artifact browser discovers configured storage profiles on
the next refresh.

## Copying data to the Mac

Use the GUI for map/cloud inspection. For a complete offline copy, use the
session fetch helper from the Mac:

```bash
./scripts/fetch_session.sh <session> [local-destination]
```

This copies the default Pi `maps/` and `bags/` paths. For a non-default
storage profile, copy the same `maps/<session>*` and `bags/<session>/` paths
from the selected Pi root, or extend the helper with that root explicitly.

Never commit maps, bags, logs, point clouds, credentials, or private-environment
scans to the repository.
