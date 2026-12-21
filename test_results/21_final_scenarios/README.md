# Final run of the three test scenarios (2026-12-17)

One headless search flight per scenario on the finished system (mission_manager, gimbal, YOLO classifier, tracker with id take-back), 600 s scored each, no commands (plain search). `run_all.sh` runs `flight.sh` (copy of `18_campus_world/flight.sh`) for the three worlds in a row.
Versions: aksa_bringup 800b83e, aksa_core 53b484f, aksa_ground_station 56220ee, aksa_interfaces 13f1857, aksa_perception 4641837 (all clean); PX4 with the local course=NAN patch and the gimbal edit of `rc_cessna/model.sdf`.

| Scenario | World | Human visits found | People found | Animal visits found | Animals found | Tracks / false | Labels correct (human, animal) | Position error median / p90 |
|---|---|---|---|---|---|---|---|---|
| 1 default | `aksa_forest` | 19/20 (95%) | 5/5 | 40/40 (100%) | 8/8 | 63 / 0 | 18/18, 45/45 | 1.36 / 2.47 m |
| 2 unseen people | `aksa_forest_unseen` | 19/23 (83%) | 5/5 | 31/34 (91%) | 8/8 | 57 / 0 | 19/19, 38/38 | 1.52 / 2.74 m |
| 3 mixed (prone survivor) | `aksa_forest_mixed` | 26/27 (96%) | 6/6 | 46/46 (100%) | 10/10 | 80 / 0 | 28/28, 52/52 | 1.39 / 2.30 m |
| total | | 64/70 (91%) | 16/16 | 117/120 (98%) | 26/26 | 200 / 0 | 65/65, 135/135 | |

- "Visit" = a target passing through the camera view (evaluator definition, see `aksa_perception/tools/evaluate_detections.py`); visit recall is the per-pass detection rate, entity recall says every person and animal was found at least once.
- Precision: 200 of 200 tracks were on a real target, every label correct (human precision 100%, animal precision 100%).
- No failsafe in any flight (`failsafe=True` never logged). One time-sync jump in flight 1, handled by perception.
- Resources: min available memory 3.69-3.75 GiB, swap untouched, perception <= 270 MiB, about 15% of one core.

## Compared with the earlier flights of the same scenarios
Earlier (Dec 1-2, body-fixed camera, before mission_manager/gimbal): default human visits 14/16 and 15/16, unseen 15/17, mixed 18/20; all with 0 false tracks; position error medians 1.31-1.51 m. The final system keeps 0 false tracks and the same position accuracy; visit recall is in the same range.

## Limits
- One 600 s flight per scenario; the scenario people move on a fixed schedule (repeatable, but not random between runs).
- Simulation only: the people in scenario 2 were never in training, but they come from the same renderer (sim-to-real untested).
- Area coverage: see "Coverage" below.

## Coverage (`tools/coverage.py`, new `gimbal` camera model, rows F1-F3 in `../coverage.csv`)
| flight | camera model | after 135 s (any / <=20 deg) | after 270 s | after 450 s |
|---|---|---|---|---|
| F1 forest | gimbal | 84.4% / 84.4% | 100% / 100% | 100% / 100% |
| F2 unseen | gimbal | 84.4% / 84.4% | 100% / 100% | 100% / 100% |
| F3 mixed | gimbal | 84.5% / 84.5% | 100% / 100% | 100% / 100% |
| F1-F3 | old body-fixed model, same logs | 89.3-89.4% / 85.4-85.9% | 100% / 98.9% | 100% / 100% |
| earlier flights A-M1 | body | 95.6-97.2% / 92.8-94.5% | 100% / 99.6-99.8% | 100% / 100% |

- The gimbal joints are not in the ULog; they are rebuilt from the logged attitude with the controller's rule (checked: camera axis 0.000 deg from vertical for 2000 random attitudes inside the joint limits). With the gimbal every view is within 20 deg, so both columns are equal. It covers less "any view" area than the body-fixed camera because the tilted body camera also looked sideways in turns, at angles where the detector was not measured to work.
- Why the 135 s figure dropped (both camera models): the TAKEOFF got slower. Since the `site:=` real-map change (2026-12-08, default `campus_lawn`, PX4 home altitude 66 m) the plane is airborne 16.4 s / 158 m after Offboard instead of 4.0 s / 38 m (all 32 flights with home alt 66 m vs. all flights with home 0 m, from the ULogs). It then misses WP0, turns back, and pass 1 takes 166 s instead of 147 s; later passes are unchanged (~132 s). Cause found and fixed afterwards: `../22_takeoff_fix/` (with the fix, 95.4% at 135 s and 99.5% at 150 s).
- At the end of pass 1 the target is met in full: 94.5-94.7% at 150 s and 100.0% at 170 s (pass 1 ends at 166 s) in all three flights, gimbal model. The old body-fixed flights reached 92.8-94.5% within 20 deg at the end of their pass 1, so the gimbal camera covers the area better per pass; only the slower takeoff delays it.

Files: `<tag>.run.log` (score + resources), `<tag>.eval.json` / `.eval.log`, `<tag>.launch.log.gz`, `<tag>.resources.csv`; ULogs `../flight_logs/2026-12-17/12_15_07`, `12_26_32`, `12_37_58` (`.ulg.gz`).
