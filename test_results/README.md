# AKSA test results (saved 2026-12-01)

> In the public repository this folder holds only the summaries (README files, tables, scenario ground truth, analysis tools, final score logs). Raw flight logs, ULogs, images and datasets stay in the project archive because of their size.

Everything here was measured **in simulation** (PX4 SITL + Gazebo). Flight tables are
regenerated from the raw score files with `python3 tools/summarize_flights.py`.

## Folders

| Folder | Content |
|---|---|
| `flights_summary.md`, `.csv` | all scored search flights, per flight and totals |
| `01_camera_timing_positioning/` | camera resolution/FOV choice, coverage estimate, thermal visibility, time sync, pose error |
| `02_flights_size_rule/` | flights A-E with the temporary size-rule classifier (baseline), tracker analysis |
| `03_failsafe/` | the random failsafes: all flights of 30 Nov, fault injection before and after the fix |
| `04_dataset/` | crop dataset summary, sample sheet, per-crop metadata, new person models |
| `05_classifier/` | training outputs, test report, mistake sheet, extra checks |
| `06_flights_yolo/` | YOLO flights (and two runs that did not complete), RViz view samples |
| `07_unit_tests/` | unit test output |
| `08_polygon_flight/` | polygon planner flights (planned path vs. flown track) |
| `09_hills_world/` | hills world and its flight |
| `10_mission_manager_step1/`, `12_mission_manager_step2/` | mission_manager state machine; commands and acks |
| `11_gimbal_spike/` | camera gimbal: nadir hold and look-at |
| `13_follow/` | first FOLLOW flights (before the camera fix) |
| `14_thermal_blank/` | thermal blank cause and fix, FOLLOW re-test on a human and an animal (2026-12-07) |
| `15_command_benchmark/` | repeated-command benchmark (response time, success rate) and the ID take-back check |
| `16_ground_station/` | PyQt5 ground station: live check against the simulation, screenshots |
| `scenarios/` | ground-truth scenario JSON of the three worlds (how to regenerate them: `versions.txt`) |
| `coverage.csv`, `tools/coverage.py` | area coverage per flight |
| `flight_logs/` | PX4 ULogs, gzip-compressed (`gunzip` before use) |
| `notes/` | copies of the project notes |
| `versions.txt` | commit hashes and software versions |

Not copied because of size: crop dataset `datasets/sim_crops/v1` (577 MB, remake with
`aksa_perception/tools/generate_dataset.py`; the same crops are in
`datasets/colab/aksa_crops_v1.zip`) and recorded camera frames
`datasets/sim_frames/2026-11-30_flight_40m` (239 MB).

## 1. Search flights

| Group | Flights | Human passes detected | Animal passes detected | Human precision | Animal precision | False tracks | Position error median / p90 |
|---|---|---|---|---|---|---|---|
| Size rule | A, C, E | 36/40 (90%) | 74/75 (99%) | 30/75 (40%) | 59/102 (58%) | 51 of 177 | 1.50 / 2.58 m |
| YOLO, scenario 1 | Y1, Y2 | 29/32 (91%) | 49/53 (92%) | 29/29 (100%) | 63/63 (100%) | 0 of 92 | 1.40 / 2.22 m |
| YOLO, scenario 2 (unseen people) | U1 | 15/17 (88%) | 18/18 (100%) | 15/15 (100%) | 22/22 (100%) | 0 of 37 | 1.51 / 2.07 m |
| YOLO, scenario 3 (mixed, 6 people, 10 animals) | M1 | 18/20 (90%) | 20/23 (87%) | 19/19 (100%) | 24/24 (100%) | 0 of 43 | 1.42 / 2.48 m |
| YOLO, all | Y1, Y2, U1, M1 | 62/69 (90%) | 87/94 (93%) | 63/63 (100%) | 109/109 (100%) | 0 of 172 | 1.43 / 2.29 m |

- **Pass**: a person or animal is inside the camera frame for at least 1 s (hidden by trees or
  not). **Detected**: a report within 5 m of it during that pass. Human pass detection is the
  recall figure; every person in view was found at least once in all clean flights.
- Scenario 1 = `aksa_forest` (its five people were all in the training set; the lion was not).
  Scenario 2 = `aksa_forest_unseen` (nurse, scrubs, sitting child: never trained).
  Scenario 3 = `aksa_forest_mixed` (2026-12-02, seed 3: prone survivor, nurse, phone visitor, sitting kid, walking person, scrubs; 10 animals; one flight M1, no failsafe, all 6 people and all 9 animals that came into view were found; 1 of the 10 animals never entered the frame).
- `perception_node` in flight: 255-275 MiB, 9-13% of one CPU core.

Cautions:
- Size-rule flights were scored for about 5-7 minutes, YOLO flights for 7.5 minutes.
- Flights A and C used an older position averaging, so their position errors are not comparable.
- Animal pass detection in scenario 1 was lower with YOLO (92%) than with the size rule (99%).
  Hiding "other" targets may explain part of it; this was not established.
- Left out of totals: B and D (failsafes). In `06_flights_yolo`, `flight1` never armed (no
  ground station) and `flight3` was stopped by a memory guard in the test script.
- The RViz view drawings were enlarged after flight U1 (appearance only).

## 1b. Area coverage per flight (2026-12-02, `tools/coverage.py`, raw numbers in `coverage.csv`)

Geometric coverage of the search area (NED x 100..400, y -150..150, 1 m cells) by the camera footprint,
computed from each ULog (EKF position and attitude, nadir body-fixed camera, HFOV 80 deg), counted from the
start of Offboard. **Headline figure: the "<= 20 deg" value**, which counts only views within 20 deg of straight down (where thermal
detection was measured to work); "any view" also counts grazing views during banked turns. Terrain relief and tree cover are ignored: this is not "a target would have been visible".

| flight | scenario | 135 s after Offboard start: <= 20 deg / any view | 270 s | 450 s (or end of flight) |
|---|---|---|---|---|
| A | aksa_forest | 92.8% / 95.6% | 99.6% / 100.0% | 100.0% / 100.0% |
| C | aksa_forest | 94.3% / 96.8% | 99.7% / 100.0% | 100.0% / 100.0% |
| E | aksa_forest | 94.2% / 97.1% | 99.8% / 100.0% | 100.0% / 100.0% |
| Y1 | aksa_forest | 94.2% / 97.2% | 99.8% / 100.0% | 100.0% / 100.0% |
| Y2 | aksa_forest | 94.5% / 97.0% | 99.7% / 100.0% | 100.0% / 100.0% |
| U1 | aksa_forest_unseen | 94.2% / 97.0% | 99.7% / 100.0% | 100.0% / 100.0% |
| M1 | aksa_forest_mixed | 94.5% / 97.0% | 99.7% / 100.0% | 100.0% / 100.0% |

Flights A, C and E lasted 399-404 s in Offboard, so their last column is the whole flight. The 90% target is met by about the end of the first pass in every flight (<= 20 deg: 92.8-94.5%) (agrees with the 99.3% estimate in section 2, which
assumed a straight pass). The 135 s column is not exactly one pass: Offboard starts with about 12 s of transit to WP0. Passes 2 and 3 run perpendicular to pass 1 and close the lane-end gaps.

## 1c. Proposal metrics check

Checked against the proposal form and interim report (`FÇ_Ara_24011937*.pdf`, 2026-12-02): the required metrics are area coverage, human precision/recall, mean ground-station command response time and success rate, and >= 3 scenarios. No other metric is named.

- Ground-station command response time and success rate (FR-07/08): MEASURED 2026-12-17, see `20_command_benchmark/`
  (42 of 42 commands successful through the ground station's link, acknowledgement median 0.8 ms / mean 9.5 ms / max 48 ms).

## 2. Camera, timing and positioning (30 Nov)

| Measurement | Result |
|---|---|
| Search area seen in pass 1 at 40 m, HFOV 80 / 70 / 60 deg (trees ignored) | 99.3% / 93.8% / 83.8% |
| Sightings with >=4 hot thermal pixels (camera within 20 deg of straight down) | humans 88% (n=95), animals 97% (n=275) |
| Projection error with true camera poses | median 0.18 m, p90 0.43 m |
| Attitude error against Gazebo truth: roll / pitch / yaw (std) | 0.45 / 0.31 / 2.74 deg (yaw mean +0.66) |
| EKF position leads truth by about 104 ms: horizontal RMS before / after correcting | 1.56 m / 0.32 m |
| Tracker change (median of latest 3 sightings), replayed on flight D: median / p90 | 1.61 / 3.01 m -> 1.41 / 2.22 m |

## 3. Failsafes

On 30 Nov, 3 of the first 10 flights had a random failsafe (logs #4, #8, #10 in
`03_failsafe/failsafe_all_flights_2026-11-30.txt`). Two causes: PX4 saw fresh Offboard commands
as old after the time-sync estimate overshot; the ground station went silent for 10 s.

| Injected fault | Before the fix | After the fix |
|---|---|---|
| Command timestamps 6.5 s old, 12 s | failsafe (log #12) | none (#13); the planner now sends timestamp 0 |
| Ground station silent, 18 s | Hold, then return-to-launch (#11) | link reported lost, stayed in Offboard (#14) |
| Gazebo frozen, 15 s | none (#11) | none (#13) |

- Each injection run ends with an expected failsafe when the test script stops the planner
  (#12 at 97 s, #13 at 201 s, #14 at 116 s).
- The ground-station step of #13 was invalid (a second ground station was connected); #14
  repeated it on an isolated network.
- After the fix: no failsafe in flights E, Y1, Y2, U1; Y1 had a natural simulator stall (time
  sync moved 4.9 s). Why the simulator stalls is still unknown.

## 4. Dataset

| Split | Worlds | Human | Animal | Other (warm rock) |
|---|---|---|---|---|
| train | 3 forests | 6106 | 5615 | 3963 |
| val | 1 forest | 527 | 468 | 324 |
| test | scenario 1 forest | 1007 | 916 | 130 |

Only in test: nurse, scrubs, sitting child, lion. Labels come from rendering every scene with and
without people/animals; 9 ambiguous regions were dropped. Distance between labelled targets and
their true position: median 0.18 m, p90 0.58 m.

## 5. Classifier (yolo26n-cls, 128 px, trained on Colab)

Training stopped at epoch 40 of 60 (best epoch 25). Test set, single crops:

| | YOLO | Size rule |
|---|---|---|
| Overall accuracy | 98.5% (2053 crops) | - |
| Human precision / recall | 98.5% / 98.9% | - |
| Animal precision / recall | 99.1% / 97.9% | - |
| Other precision / recall | 94.9% / 100% | - |
| People used in training (756) | 99.2% | 92.2% |
| People never seen (251) | 98.0% | 100% |
| Animals used in training (712) | 97.9% | 68.8% |
| Lion, never seen (204) | 98.0% | 51.0% |
| Warm rocks (130) | 100% | 0% |
| Under 10 hot pixels (269) | 93.3% | 63.6% |

- Same accuracy (98.54%) reproduced on the laptop and with the node's own classifier code.
- Target painted over (+14 px margin): 1% of human crops still called human (no sign that people
  are recognised from the background). Animal crops: 14% still right, possibly body parts
  outside the painted area.
- Laptop CPU, simulator off: about 1 ms per crop with default threads; in the node (1 thread)
  2.1 ms for 1 crop, 15 ms for 8.
- Cautions: training and testing use the same simulator; only 3 unseen people and 1 unseen
  species; the test "other" crops come from 8 rocks.

## 6. Coverage planner (23 and 26 Nov, from the project notes)

These figures were measured at the time; the analysis outputs were not kept, only the logs.
- All 12 waypoints reached in one Offboard run (`2026-11-23/14_03_50`).
- Take-off after spawning toward the first waypoint: 3.7 s / 33 m ground roll (`2026-11-23/15_57_59`).
- Repeated search, 11-minute run on 26 Nov: 4 full passes and most of a 5th, cross-track error
  <= 8 m mid-lane, about 134 s per pass (which 26 Nov log is this run has not been identified).
- Real track within 4.6 m of the predicted path 95% of the time (max 7.5 m).

## 7. Unit tests

`aksa_perception`: 21 of 21 pass. `aksa_core` and `aksa_bringup`: their code-style checks
(flake8, pep257) fail; these packages have no functional tests.

## Still to measure (for the report)

- Done 2026-12-17: ground-station command response time and success rate (`20_command_benchmark/`).
- Done 2026-12-02: third scenario (section 1) and area coverage per flight (section 1b).
- `17_real_map/`: topographic map background and real-world anchor near YTU Davutpasa (sites, tiles, flight check, heading check).
- `18_campus_world/`: bonus world built from OpenStreetMap around YTU Davutpasa (generator, limits, two flights, contact sheet).
- `19_gpu_lag/`: why the host stutters with the simulation (the Gazebo window saturates the 2 GB GPU; headless numbers).
- `20_command_benchmark/`: final command benchmark through GroundLink (42/42, after-pass areas 6/6, 33 min flight, no failsafe); replaces cb1 in `15_command_benchmark/`.
- `21_final_scenarios/`: final run of the three test scenarios on the finished system (2026-12-17): people 16/16, animals 26/26, 200 tracks, 0 false, all labels correct.
- Coverage of the final flights (gimbal camera model, 2026-12-17): 100% at the end of pass 1 (170 s), see `21_final_scenarios/README.md`; takeoff slower since `site:=` (16 s instead of 4 s ground roll).
- `22_takeoff_fix/`: slow takeoff with a real-site home altitude (TECS altitude reference started at 0 m), PX4 patch, takeoff back to 4.0 s / 38 m (2026-12-17).
- `23_delivery/`: fresh-clone build check, heartbeat stand-in test (network-isolated), delivery changes (2026-12-17).
