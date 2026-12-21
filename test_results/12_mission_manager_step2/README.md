# mission_manager step 2: commands with acknowledgements (2026-12-02)
New: `MissionCommand.msg` (/aksa/command), `CommandAck.msg` (/aksa/command_ack), `MissionStatus.area_queued`; the mission_manager handles
CONTINUE_SEARCH, RETURN_HOME (circle of radius 80 m around the spawn point, no landing), SET_AREA (apply NOW = force, AFTER_PASS = queue of length 1;
empty polygon = default rectangle), FOLLOW (rejected: not implemented). Repeated command ids are answered again, not executed again.
CLI: `ros2 run aksa_core mission_command continue|return|follow ID|area now|queue|reset "x,y;..."` (prints acks and response times;
its first print had a unit bug, microseconds labelled ms, fixed afterwards: values below are from the node's own log, `mission_log.csv`).
Offline: test/test_mission_manager.py (7 tests with a real node and a probe, no PX4) + 54 planner tests pass.

Flight mt1 (default world, headless, no perception, `command_flight.sh`; no failsafe, nav states Hold/Offboard only):
| command | ACCEPTED/REJECTED after | DONE after | note |
|---|---|---|---|
| SET_AREA now (9-vertex polygon) | 73 ms | 74 ms | first command of a fresh CLI process (DDS discovery) |
| SET_AREA queue (square) | 14 ms | 39.2 s (applied at the end of the pass) | |
| RETURN_HOME | 0.5 ms | 11.6 s (plane circling home) | circle: distance from home median 75 m, 64-77 m, altitude 40.6 m |
| SET_AREA now while returning | 6 ms (queued) | 17.1 s (at CONTINUE_SEARCH) | |
| FOLLOW 1 | 1049 ms REJECTED | - | the first copy was lost, the CLI sent it again after 1 s |
| CONTINUE_SEARCH | 81 ms | 88 ms | applied the queued area, back to SEARCH |
| SET_AREA reset | 1.1 ms | 1.6 ms | |
Response time here = ack stamp - the sender's command stamp (ROS wall clock, one machine). Short times are communication only; DONE times for
queue and return are flight time, not a delay of the software. The CLI is a new process per command, so DDS discovery adds time (the 73 ms and the
1 s retransmit); a permanently running ground station will not pay that. NOT measured: many repetitions (success rate), FOLLOW.
