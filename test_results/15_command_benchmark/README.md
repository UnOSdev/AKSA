# Command benchmark and ID take-back check (2026-12-07)
## cb1: repeated commands from one long-lived node (`command_benchmark.py`, `bench_flight.sh`)
Headless flight, aksa_forest, 5 cycles, 35 commands, each sent once (no retransmission). Success = ACCEPTED within 1 s and DONE within the command's timeout.
Response time = ack stamp - command stamp (ROS wall clock, one machine, so software and middleware only).
| command | sent | success | ACCEPTED median / p95 / max (ms) | DONE median / p95 / max |
|---|---|---|---|---|
| CONTINUE_SEARCH | 10 | 10 | 0.4 / 0.7 / 0.7 | 16.9 / 42.3 / 42.5 ms |
| FOLLOW | 5 | 3 | 0.7 / 0.7 / 0.7 (n=3) | 145.5 / 181.4 / 185.4 ms (n=3) |
| RETURN_HOME | 5 | 5 | 0.3 / 0.8 / 0.9 | 11.7 / 19.6 / 20.6 s (flight time until the plane circles home) |
| SET_AREA | 15 | 15 | 15.2 / 35.2 / 39.5 | 7.0 / 33.9 / 33.9 ms (n=10 "now" and reset; the 5 queued ones have no DONE until the pass ends) |
Total 33 of 35. The two FOLLOW failures were `REJECTED unknown target id`: the script sent FOLLOW 2 ms after perception's first report of that target, before the mission_manager had it (a benchmark race, not a manager fault; an operator cannot click that fast). The script now waits until a target has been known for 2 s. The cb1 numbers are as measured, not corrected.
Files: `cb1.log` (every command), `cb1.json`, `cb1.eval.json` (scored flight), `cb1.launch.log`.

## ID take-back, found wrong in cb1 and fixed
cb1 flew with the first version (animal 5 m/s, reach 40 m, no gap limit, ambiguity 1.3): 28 take-backs in 950 s and 8 of 91 ids on two different animals (wrong merges; humans none), checked with `tools/id_purity.py`.
New limits: gap at most 20 s, reach at most 25 m, human 1.5 / animal 3.5 m/s, ambiguity 1.5 (aksa_perception commit after 45980e4).
tr2 (600 s, plain search, new limits): 4 take-backs, 0 wrong merges, 60 ids over 497 s (human visits 20/20, animal 33/33, 0 false tracks, labels 100 % correct, position error median 1.34 m / p90 2.19 m, no failsafe).
Limits of this check: one flight each, different conditions (cb1 had commands and a RETURN_HOME circle, tr2 did not); no control flight with the take-back switched off, so the effect on the number of ids per entity (tr2 mean 4.6) is not measured. 0 wrong merges in 4 events is a small sample.
