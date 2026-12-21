# Slow takeoff with a real-site home altitude: cause and PX4 fix (2026-12-17)

## Symptom
Since `site:=` (2026-12-08, default `campus_lawn`, PX4 home altitude 66 m) every flight rolled 158 m / 16.4 s on the ground before lifting off (was 38 m / 4.0 s with home altitude 0), missed WP0 and turned back; pass 1 took 166 s instead of 147 s. Found while re-measuring coverage (`21_final_scenarios/README.md`).

## Cause (ULogs 2026-12-08 12_30_24 home 0 m vs 12_59_27 home 66 m, PX4 source)
- TECS (fixed-wing altitude/speed controller) starts ~3 s before the EKF has its global origin. `FwLateralLongitudinalControl::updateAltitudeAndHeightRate` then uses a datum of 0, so TECS's altitude reference starts at ~0 m.
- When the origin arrives the AMSL altitude jumps to 66 m. This is not a z reset, so nothing re-initialises TECS (`handle_alt_step` only runs on a `z_reset_counter` change in manual altitude modes). The reference slews up at ~3 m/s and was at 23.8 m when Offboard started (8 s after boot).
- TECS therefore saw the plane 40 m above its reference: height-rate setpoint -3.5 m/s (max sink), pitch setpoint -15 deg, throttle down to 0.28; the plane even slowed from 9.6 to 6.6 m/s on the ground until the reference reached 66 m at about t+14 s.
- Air density (1.215 vs 1.225 kg/m3) plays no part.

## Fix
`aksa_bringup/patches/px4-tecs-datum-step.patch` (uncommitted local change in the PX4 tree, like the other two patches): when the datum used for `altitude_msl` changes, call `_tecs.handle_alt_step(altitude, height rate)`. PX4 rebuilt with `make px4_sitl_default`.

## Test (aksa_forest, headless, 300 s scored each)
| flight | home alt | airborne after | TECS reference at Offboard | pass 1 | coverage (gimbal) 135 / 150 / 170 s | detections |
|---|---|---|---|---|---|---|
| before fix (32 flights, 2026-12-08..17) | 66 m | 16.4 s / 158 m | 23.8 m (alt 66.4) | 166 s | 84.4 / 94.5 / 100% | |
| fix_campus_lawn (15_33_25) | 66 m | **4.0 s / 38 m** | 66.1 m (alt 66.1) | 147 s | 95.4 / 99.5 / 99.7% | people 5/5, animals 8/8, 29 tracks 0 false, error median 1.27 m |
| fix_none (15_39_49) | 0 m | 4.3 s / 41 m | -0.3 m (alt -0.4) | 148 s | 95.6 / 99.7 / 99.8% | people 5/5, animals 8/8, 29 tracks 0 false, error median 1.20 m |

No failsafe in either flight. The takeoff with home 66 m is now the same as with home 0 (and as the 2026-12-01 flights: 4.0 s / 37-38 m). Coverage at 170 s shows 99.7% because the 300 s run cut the last fraction; the 600 s runs of `21_final_scenarios` reached 100%.

## Effect on earlier results
`20_command_benchmark` and `21_final_scenarios` were flown with the slow takeoff. Their detection, labelling and command numbers do not depend on it (takeoff happens before the search area); only the timing of pass 1 and the coverage at 135 s do.
Files: `fix_*.run.log`, `.eval.json/.log`, `.launch.log.gz`, `.resources.csv`; ULogs in `../flight_logs/2026-12-17/`; `flight.sh` here takes `SITE=<site>`.
