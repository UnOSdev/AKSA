# 19 Host lag ("twitching") and the GPU (2026-12-08)

Symptom (user): while the simulation runs, the whole desktop stutters: text just typed disappears for a split second and comes back, everything on screen flickers when something changes. Reported twice (first while zooming the map, then with the campus world).

Evidence
- Live snapshot with the campus world, Gazebo window and ground station running: GPU (NVIDIA MX350, 2048 MiB) 1611 MiB used, utilisation 100 %. At the same moment memory pressure was 0 (`/proc/pressure/memory`, full avg 0), swap not moving (vmstat si/so about 0), CPU about 44 % idle. So not RAM, not CPU: the GPU, which also draws the user's desktop.
- Controlled comparison (`gpu_ab.sh`, no ground-station window and no RViz, 75 s after start, then 15 samples; `gpu_ab.txt`). The desktop and QGC alone use 607 MiB and 6 % of the GPU.

| configuration | video memory (MiB) | GPU utilisation |
|---|---|---|
| idle, nothing of ours running | 607 | 6 % |
| campus, headless (no Gazebo window) | 1160 | 13 % |
| campus, with Gazebo window | 1797 | 46 % |
| forest, with Gazebo window | 1938 | 87 % |
| forest, headless | 1302 | 19 % |

- Reading: the Gazebo WINDOW is what loads the GPU (about +640 MiB and +35 to +70 points of utilisation); the server's two cameras alone cost 13-19 %. With the window, video memory sits at 1800-1940 of 2048 MiB, close to full, on a card that also draws the desktop: that matches whole-screen stutter. The forest world with the window was even heavier than the campus here, which fits the user's "same as before". One 15 s sample per configuration, so differences of a few points are noise; the ordering headless vs window is large and clear.

What helps (measured): run without the Gazebo window and keep the ground station: `ros2 launch aksa_bringup simulation.launch.py headless:=true ground_station:=true` (the ground station is software-drawn Qt, no GPU; its camera panel shows what the plane sees; RViz is off by default in our runs with `rviz:=false`). Not measured with this exact combination on the user's screen: the numbers above are for headless without the ground station, which adds CPU only.
Not tried: lowering the Gazebo window's own rendering cost (shadows, window size). Server shadows must stay (they change the camera images).

## What can be optimised? (user asked, 2026-12-08; forest world WITH the Gazebo window)
Method: `gui_opt.sh` and `gui_opt2.sh`, one change at a time, 75 s after start, 15 one-second GPU samples (`gui_opt.txt`, `gui_opt2.txt`). CAVEAT that limits every number below: the user's browser was playing a video on the same GPU during the runs (seen by accident in desktop screenshots, which were deleted), and a window hidden behind other windows may not render; utilisation swung between runs (the same baseline read 87 %, 98 % and 68 %). Treat utilisation as rough, video memory as the more reliable figure.

| change | video memory | GPU utilisation | note |
|---|---|---|---|
| baseline: window with ogre2, shadows | 1959 / 1892 MiB | 98 % / 68 % | two runs |
| window renderer ogre (version 1) | 1437 / 1477 MiB | 97 % / 65 % | repeats: about 0.4-0.5 GiB less video memory; look NOT checked |
| shadows off in the world | 1747 MiB | 73 % | one run; shadows are shared with the sensor cameras, so this changes the RGB images |
| both cameras at 5 Hz instead of 10 Hz | 1888 MiB | 91 % | within noise |
| smaller window (640 x 540) | 1772 MiB | 100 % | no clear gain (one run) |
| ogre1 + smaller window | 1500 MiB | 82 % | one run |

Findings
- The consistent effect: `--render-engine-gui ogre` frees about 0.4-0.5 GiB of the 2 GiB card (1.89 -> 1.48 GiB); with the desktop at about 0.6 GiB that moves the total from nearly full to about 1.1 of 2 GiB. If the flicker is video-memory pressure (likely, but not proven), this is the candidate. Launch option added: `gui_args:="--render-engine-gui ogre"` (extra options for `gz sim -g`). Not verified: how the world looks in that window, and that the chase camera still works. The Screenshot service of the window gave no file, so there is no picture.
- Shadows are the one scene setting that clearly lowers GPU load, but they are part of what the RGB camera sees: not changed for the main world.
- Our nodes: none uses the GPU (perception is onnxruntime on the CPU, about 10-14 % of one core; the bridge and gimbal nodes are small). RViz is OpenGL: if it runs beside the window it adds GPU load (`rviz:=false`).
- World geometry (forest: about 3000 trees of 100 two-sided leaf cards, roughly 1.2 million triangles, drawn again for shadows) is what loads the window; the options that cut it (fewer or one-sided leaf cards, fewer trees) change what the cameras see (measured see-through, thermal visibility) and would need the flights repeated, so none was applied.

## Clean comparison, user away (2026-12-08, 16:06-16:28; `gui_clean.sh`, `gui_clean.txt`)
Desktop quiet (idle 431 MiB / 4 % before, 412 MiB / 8 % after), no browser video; each combination twice in alternating order, 80 s after start, 20 samples. Pictures of the Gazebo WINDOW only (never the desktop, grabbed by its rectangle): `window_<world>_<renderer>.png`.

| world | window renderer | video memory (MiB) | GPU utilisation |
|---|---|---|---|
| forest | ogre2 (default) | 1682, 1682 | 83 %, 82 % |
| forest | ogre (v1) | 1264, 1268 | 81 %, 81 % |
| campus | ogre2 (default) | 1543, 1589 | 58 %, 58 % |
| campus | ogre (v1) | 1208, 1210 | 57 %, 56 % |

- The lighter window renderer saves about 0.4 GiB of video memory in both worlds (forest 1682 -> 1266, campus 1566 -> 1209); repeatable to a few MiB. With the desktop at about 0.4 GiB that leaves 0.4-0.5 GiB of 2 GiB free instead of 0.0-0.1. GPU utilisation does NOT change (forest about 82 %, campus about 57 %): the window is bound by drawing the scene, not by memory.
- Utilisation is much steadier than in the earlier noisy runs (forest 81-83 %), so the forest world with the window costs about 25 points more than the campus world.
- Looks (pictures): ogre = deeper colours and crisper tree shadows, ogre2 = paler; the plane stays in the chase view in both. Only the Gazebo window uses it: the sensor cameras (and so perception) stay on ogre2 on the server, no result changes.
- Not shown: that the flicker goes away. The forest window at about 82 % utilisation still leaves little GPU time for the desktop; only the user's own use can tell whether freeing the memory is enough.
- Gazebo's own `/gui/screenshot` service answers true but writes no file (with ogre); the window grab uses python-xlib (installed into the scratchpad) to find the window rectangle.
