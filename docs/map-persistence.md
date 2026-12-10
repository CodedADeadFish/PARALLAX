# Saving a live map

Build the image after the map-server addition:

```bash
docker compose -f docker/compose.yaml build
```

While `scripts/run_2d_mapping.sh` is running in another terminal, save the current map:

```bash
./scripts/save_live_map.sh monday-room
```

This creates `maps/monday-room.yaml` and `maps/monday-room.pgm`. Keep the MCAP bag as the authoritative raw recording; the image is a presentation artifact.
