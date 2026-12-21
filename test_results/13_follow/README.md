# FOLLOW flights (2026-12-02, uncommitted code; aksa_forest, perception + gimbal look-at, headless)
Driver: follow_driver.py (FOLLOW the freshest human, 80 s, CONTINUE_SEARCH, same for an animal); follow_flight.sh.
## Findings
- Thermal channel was BLIND while orbiting: gimbal roll needs ~69 deg (bank + atan(R/h)); beyond ~0.8 rad the
  landing-gear wheels (0.3 m beside the camera) fill the thermal lens (uniform 28639 frames: 100% at >=0.85 rad,
  0% below 0.8). `gimbal_controller.LIMIT` 1.2 -> 0.72 rad (target ~28 deg off axis, inside the 40 deg half FOV):
  blank frames 98/241 -> ~5-14/311. Probably also the blank thermal view seen in RViz on turns.
- A fixed orbit around the last sighting loses a target that walks away (human 1 m/s, animal 3 m/s):
  added re-acquisition (no report for 15 s -> 60 m circle, camera nadir; params follow_reacquire_s/_radius), default radius 28 m.
- Acks: ACCEPTED ~0.5-2 ms, DONE ("circling") 125-200 ms; CONTINUE_SEARCH DONE ~1-6 ms.
## Results (radius 28, lead 25)
- fl8: human followed well (37 reports, longest silence 5 s, reported within 15 s 100% of the time, distance ~34 m).
  The animal picked was a stale id (last seen minutes before): lost (a driver problem).
- fl9 (freshest-id picking): human 6 reports (longest silence 53 s), animal 1 report; run-to-run variance is large.
- Conclusion: following a MOVING target is not reliable yet (human ok in 1 of 2 runs, animal 0 of 2 valid);
  stationary-start targets are held. Cause: positions arrive only while the target is in view, speed estimate starts empty.
