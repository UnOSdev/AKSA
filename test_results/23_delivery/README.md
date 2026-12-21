# Delivery checks (2026-12-17)

## Fresh-clone build
All six repos (5 AKSA packages at their committed HEAD + px4_msgs 6bcc947) cloned into an empty workspace and built with `colcon build`: 6/6 packages, 4 min 58 s. The generated worlds and models (591 files) are byte-identical (MD5) to the live install; launch file and classifier model identical. So nothing the simulation needs exists only on this disk.

## Ground-station heartbeat stand-in (`gcs_heartbeat:=true`, new default)
`aksa_bringup/gcs_heartbeat.py` sends a GCS heartbeat once a second to PX4's offboard MAVLink link (UDP 14580), not to QGC's port 14550; PX4's commander accepts a GCS heartbeat on any link (`Commander.cpp`, `telemetry_status.heartbeat_type_gcs`).
Both runs inside `unshare -n` (own network namespace, `lo_up.py`) so QGroundControl on the host could not supply a heartbeat:
| run | result |
|---|---|
| `gcs_heartbeat:=false` | not armed: 180 x "Preflight Fail: No connection to the GCS" (isolation works) |
| `gcs_heartbeat:=true` (240 s scored) | armed, Offboard, no failsafe; people 5/5, animals 8/8, 26 tracks 0 false, error median 1.34 m; nothing left running afterwards |

## Fresh PX4 parameters (as in a new image)
`run_noparams.sh`: `rootfs/parameters*.bson` moved aside for one 180 s flight (network-isolated, heartbeat stand-in), restored afterwards (MD5 identical to the copy in `saved_params/`). Result: armed, Offboard, no failsafe; people 4/4 in view, animals 8/8, 22 tracks 0 false, error median 1.25 m. So nothing in the saved parameters (only automatic calibration values plus COM_DLL_EXCEPT / COM_RCL_EXCEPT, which the launch file sets) is needed; a fresh image flies.

## Other delivery changes (not flown)
- Map tiles shipped in `aksa_ground_station/map_tiles/` (175 tiles + ATTRIBUTION.md), found through the package share folder (`AKSA_TILE_DIR` overrides). Ground-station unit tests 17/17 pass.
- Licence AGPL-3.0-only in all 5 package.xml / setup.py, LICENSE file (official text from gnu.org) in each package.
- `docker/` (Dockerfile, run.sh, entrypoint.sh, dockerignore template, README draft): NOT built here (no Docker inside the container); `shellcheck` only gives info notes.
