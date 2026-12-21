# 17 Real map background and real-world anchor (2026-12-08)

What: the ground station map gets a topographic OpenTopoMap background, and PX4's home is moved to a real place near Yildiz Technical University (Davutpasa). Four sites in `aksa_ground_station/sites.json` (campus_lawn = default, campus_stadium, teknopark_slope, north_campus); launch arg `site:=NAME`, `site:=none` = old behaviour (PX4's default home, no map). Home = spawn point, the 300 x 300 m search area lies 100-400 m north of it. Elevation from Open-Meteo (Copernicus DEM, 90 m), so only roughly right. The Gazebo forest is NOT the real terrain under the map: the map is a georeferenced backdrop.

Tiles: `ros2 run aksa_ground_station fetch_tiles` (175 tiles, 5.3 MB, z13-17, 1 request/s) into `datasets/map_tiles/` (env AKSA_TILE_DIR). The window reads tiles from disk only, never from the network (a slow fetch would block the Qt timer that also pumps ROS). z17 is OpenTopoMap's last level. Attribution is drawn on the map.

Checks
- `map_nosim.png`: window with the real map (no simulation), lat/lon of cursor and plane, compass, scale, credit.
- Offline tests: 17 pass (geo round trip, tile maths, a made-up flat-colour tile lands at the right pixel, toggle off, no site = no crash).
- Flight `site1` (headless, default site, 450 s scored, same world as flights 2 and 4 of step 5): PX4 log "Setting world origin to lat 41.020372, lon 28.892584, alt 66.0"; ULog `vehicle_local_position` ref_lat/lon 41.020372/28.892584, ref_alt 66.1 m. No failsafe. Visits human 14/15 (5/5 people), animal 32/32 (8/8); 50 tracks, 0 false; human 13/13 and animal 37/37 labelled correctly; position error median 1.60 m, p90 2.86 m (118 messages).
- Heading check (does the new origin bias PX4's yaw? the sim compass field is fixed, PX4's magnetic model is not): heading minus ground-track direction in straight flight over 10 m/s: mean 0.84 deg (this flight), 1.54 and 1.04 deg (two flights of 2026-12-01). No extra bias.
- Honest note: position error 1.60 m vs 1.31-1.57 m in earlier flights on other worlds/seeds; one flight, within that spread, not shown to differ.
- `flight.sh` hung at the end (launch started in the background ignores SIGINT); the score was complete, leftovers were killed by PID.

Not done yet: the ground station still takes its anchor from `--site` (launch passes it), not from PX4's `ref_lat/ref_lon`; a live look at the window on a flying plane.

## Lag when zooming out (user report, 2026-12-08)
- Not reproduced as a whole-PC stall: on the real display a zoom-out step cost 8-26 ms CPU with the map and 2-6 ms without; zooming out is capped at 0.2 px/m (z15, about 60 tiles); memory about 80 MB.
- Found and removed a real waste: the map redrew every tile (smooth scaling + transparency) on every repaint, i.e. at 5 Hz and on every mouse move over the map (100+ per second while the mouse moves, which overlaps with zooming). Now the background is rendered once per view and reused: repaint with an unchanged view 1.5 ms CPU (was ~10-20 ms); a changed view still costs one render (7-18 ms). 17 tests pass.
- Not verified on the user's machine under the full simulation load: if it still stutters, measure there.
