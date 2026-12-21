# Ground station (PyQt5), first version (2026-12-07)
Package `aksa_ground_station` (own git repo). `ros2 run aksa_ground_station ground_station`, or `ros2 launch aksa_bringup simulation.launch.py ground_station:=true`.
Layers: `ground_link.py` (ROS client, no Qt: state, commands with acks, retransmission after 1 s, CSV log in ~/.ros/aksa_ground_station/), `map_view.py` (map drawn with Qt), `main_window.py` (panels).
Offline tests (9, `test/`): GroundLink against a real mission_manager (commands, acks, duplicates, marker decoding, replayed detection ages) and MapView with simulated mouse clicks (offscreen Qt). Do NOT run them while the simulation is running: the test mission_manager would join the live PX4 topics.

## Live check, `live_check.py` (drives the real window like an operator against the running simulation; pictures in `live1/`, `live2/`)
| step | live1 | live2 |
|---|---|---|
| click human #1 on the map, Follow | done: ack 0.6 ms, done 100 ms | accepted 0.6 ms; target #1 had last been seen 58 s before (stale), so no "circling" DONE, ended by CONTINUE_SEARCH |
| Continue search | done, ack 0.5 ms | done |
| draw a concave 6-corner area with mouse clicks, close it | no error, no warning, Apply enabled | same |
| Apply now | done: ack 30 ms | done: ack 28 ms |
| Return home | done after 14.0 s (flight time) | done after 15.9 s |
| Continue search, Back to default | done; status 4 corners again | same |
live2's stale target was a ground-station bug (replayed detections were aged by arrival time); fixed by ageing from each detection's own simulation stamp (test added). Screenshots were taken from the window itself (`window.grab`).
Not tried: Apply after this pass in the GUI, FOLLOW on an animal from the GUI, a rejected shape in the GUI (the shape check is the planner's own `validate_polygon`, covered by the planner tests), long runs.

## Camera panel and default start (2026-12-08)
- Camera panel under the map: RGB / Thermal / Off (the annotated views perception draws for RViz; only the chosen one is subscribed, RGB frames are shrunk to 640 px on arrival). Live check `live_camera.py` (`live3/`): 5.0 pictures/s in both modes, none when off; RGB shows the red `human 1.00 #4` box, thermal shows the false-colour image with candidate boxes (`other #7`, `other #8` = warm rocks). `x_display.png` is the real window the launch file started on the user's display.
- `ground_station` launch argument defaults to `auto`: the window starts unless `headless:=true` (so the headless flight scripts are unchanged); `true` / `false` force it.
- PX4 denies arming without a ground-station heartbeat (`NAV_DLL_ACT=2`): with the window as the only station the plane did not take off until QGroundControl was started (it then armed and flew). A heartbeat from the ground station itself is not built.

- 2026-12-08 (user's request, the width allowed it): the camera panel shows RGB and thermal SIDE BY SIDE, no switch, no legend, "N pictures/s, WxH" under each. `GroundLink.enable_cameras()` subscribes to both views (the window calls it; scripts do not). Tests ran in their own ROS domain (`ROS_DOMAIN_ID=77`) because the simulation was up. Picture: `two_cameras.png` (recorded frames, `render_two_cameras.py`).
- 2026-12-08: map background dimmed (default brightness 0.5, slider next to the checkbox) because the lines and markers were hard to see on the bright topographic tiles; grid labels get a dark backing over the map. `map_dim.png`.
