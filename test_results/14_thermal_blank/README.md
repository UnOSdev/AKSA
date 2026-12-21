# Thermal blanks and FOLLOW re-test (2026-12-07)
Code state: uncommitted at the time of tb1/tb2, committed afterwards (aksa_perception 45980e4, aksa_bringup 14a81e7, aksa_core 53b484f). Scenario `aksa_forest`, perception + gimbal look-at, orbit radius 28 m, lead 40 m.

## Thermal image blank (tb1 -> tb2)
- tb1 (gimbal pivot 0.08 m under the body, roll limit 0.72): 91 of 2574 thermal frames were uniform (every pixel 28639 = 286.39 K ambient).
  Blank frames start at about 0.75 rad of TOTAL tilt (arccos(cos roll cos pitch)) between camera axis and body-down; at gimbal pitch > 0.3 rad 35 of 35 frames were blank.
  Our own bridge (`gz_camera_bridge`) copies the Gazebo bytes unchanged and the gimbal controller only clamps its command, so the frames are blank as rendered. The Gazebo renderer source was NOT read (only headers are installed); the tb2 result makes a renderer-side angle limit unlikely.
- tb2 (gimbal pivot 0.30 m under the body, roll limit 1.15): 0 of 2890 frames blank, 1397 frames between 1.1 and 1.16 rad.
- The earlier explanation (wheels) was wrong: the wheels have a 3 cm radius and sit inside the 0.5 m near clip.
- Files: `blank_log.py` (per-frame log), `tb1.blank.csv`, `tb2.blank.csv`, `follow_flight.sh`, `follow_driver.py`, `rc_cessna_model.sdf.before`.

## FOLLOW, same flights
| | tb1 | tb2 |
|---|---|---|
| target reported within 5 s | 26 % | 98 % |
| status age > 15 s (target lost) | 61 % | 0 % |
| longest silence, human / animal | 5.2 s (human only) | 3.2 s / 3.0 s |

## FOLLOW with RViz open, `follow_watch.py` (distance between the target estimate and the ground point at the image centre, 120 s each)
| run | target | median | p90 | max | within 20 m | oldest report |
|---|---|---|---|---|---|---|
| rviz1 | human id 1 | 11.1 m | 16.3 m | 22.2 m | 99 % | 3.3 s |
| animal1 | animal id 2 | 9.7 m | 25.6 m | 32.1 m | 78 % | 2.7 s |

The footprint is about 67 m wide at 40 m. The offset is against the manager's estimate, not against the true position. One run per target type. ID take-back fired twice in animal1 (not checked against the truth).
