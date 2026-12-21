# Command benchmark through the ground station link, cb2 (2026-12-17)

Replaces `15_command_benchmark/cb1` as the result for the proposal metric "ground-station command response time and success rate" (FR-07/08).

## Setup
- Headless flight, world `aksa_forest`, 2000 s, started by `bench_flight.sh cb2 6 2000` (`flight.sh` = copy of `18_campus_world/flight.sh`: heartbeat stand-in, scoring, memory guard).
- `command_benchmark.py` sends every command through `aksa_ground_station.ground_link.GroundLink`, the class the operator's window uses (retransmission after 1 s without an answer, up to 2 times; same id and stamp).
- 6 cycles, each: FOLLOW a target known for at least 2 s (human and animal in turn; fixes cb1's race), hold 20 s, CONTINUE_SEARCH; RETURN_HOME, CONTINUE_SEARCH; SET_AREA now (3 shapes in turn, one concave); SET_AREA **after this pass**, waiting up to 300 s for its DONE; SET_AREA reset.
- Success = ACCEPTED within 1 s, and DONE within the command's timeout (15 s; RETURN_HOME 90 s; after-pass area 300 s).
- Response time = ack stamp - command stamp (ROS wall clock, one machine: software + middleware, no radio link).

## Result: 42 of 42 successful, 0 retransmissions, 0 REJECTED / FAILED / lost
| command | sent | success | ACCEPTED median / mean / max (ms) | DONE median / max |
|---|---|---|---|---|
| CONTINUE_SEARCH | 12 | 12 | 0.4 / 0.5 / 0.8 | 1.0 / 1.7 ms |
| FOLLOW (3 human, 3 animal) | 6 | 6 | 0.5 / 0.5 / 0.8 | 166 ms / 5.5 s |
| RETURN_HOME | 6 | 6 | 0.6 / 0.8 / 1.9 | 18.3 / 21.7 s (flight until circling home) |
| SET_AREA now + reset | 12 | 12 | | 9.3 / 48.0 ms |
| SET_AREA after this pass | 6 | 6 | | 57.3 / 66.5 s (waits for the end of the pass) |
| all | 42 | 42 | 0.8 / 9.5 / 47.6 | |

- ACCEPTED for SET_AREA (mean 21 ms) is slower than the other commands because the polygon is planned before the answer.
- FOLLOW DONE = the plane is within follow radius + 25 m of the target (`mission_manager_node.py`), so it includes flight time. Four were DONE in 120-172 ms; the two animal follows of 5.1 and 5.5 s were targets the plane had already flown past.
- "Apply after pass" (never completed in cb1) worked 6 of 6: the queued area became the plan at the end of the pass ("applied at the end of the pass").

## Flight during the benchmark (also a long-run check: 33 min)
- No failsafe (only nav_state 31 -> 4 -> 14 at start, `failsafe=True` never logged). One time-sync jump of -210 ms at ~1190 s, handled by perception.
- Detection score (`cb2.eval.log`): human visits 79/86, all 5 people; animal visits 127/144, all 8 animals; 223 tracks, 0 false; labels 73/73 human, 150/150 animal; position error median 1.52 m, p90 2.71 m (the plane spends much time circling targets and home, at gimbal look-at angles).
- Resources: min available memory 3505 MiB, swap untouched, perception 274 MiB max, 5 min CPU in 2001 s.

## Limits
- One flight, one machine, no radio link or packet loss: the times are software latencies, not field values. Retransmission was never needed, so its path is tested only by unit tests.
- The commands came from a script on a fixed schedule, not from a person clicking in the window (the user did try the window live and reported it works, 2026-12-17).

Files: `cb2.log` (every command), `cb2.json`, `commands_20261217_112522.csv` (GroundLink's own record), `cb2.eval.json` / `.log` (scored flight), `cb2.launch.log.gz`, `cb2.resources.csv`; ULog `../flight_logs/2026-12-17/11_24_49.ulg.gz`.
