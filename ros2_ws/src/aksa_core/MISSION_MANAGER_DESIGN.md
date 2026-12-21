# mission_manager design (draft 2026-12-02, answers of the user added, nothing implemented)

User decisions (2026-12-02): search by default; FOLLOW only when the operator orders it, for humans and
animals; stationary target = orbit above it, slow target = orbit whose centre moves with it, fast target =
follow it at the needed speed; follow speed configurable; no time limit (follows until the operator orders
CONTINUE_SEARCH); area changes have two modes chosen by the operator: ADD TO QUEUE (finish the current
path first) or FORCE (change path at once); altitude 40 m unless the numbers below say otherwise.

Goal: one node owns the plane (arm, Offboard, setpoints, state) and takes operator commands with
acknowledgements, so the proposal metrics (FR-07/08, command response time, success rate) can be
measured. The ground_station (PyQt5) only talks to it through topics.

## 1. Who does what
- `mission_manager` = today's `coverage_planner_node` plus a state machine and the command
  interface. Geometry stays in `polygon_coverage.py` and `path_prediction.py` (pure, tested).
  Reason for merging instead of a second node: exactly one publisher of `/fmu/in/*` setpoints,
  no two nodes fighting over Offboard.
- `perception_node` unchanged; mission_manager subscribes to `/aksa/detections`.
- `ground_station` (later): publishes commands, shows status, acks and detections.
- `coverage_planner` stays in the package until mission_manager works, then the launch file swaps.

## 2. States
```
PREFLIGHT -> SEARCH <-> FOLLOW
                 \         /
                  -> RETURN (loiter at home)
```
- PREFLIGHT: wait for position and vehicle status, stream setpoints, request Offboard, arm
  (today's logic, plus retry if Offboard drops and a staleness check on `vehicle_local_position`).
  There is still no real takeoff phase (the plane spawns facing WP0 and climbs onto the first leg).
- SEARCH: the polygon lawnmower, passes alternate direction (today's behaviour).
- FOLLOW(target_id): orbit around the target's last known position (section 5).
- RETURN: fly to home and orbit there. No landing (out of scope).
- A human detection does NOT change the state by itself: it goes to the ground station. FOLLOW
  begins on the operator's command (proposal: "ground_station sends follow"). Open question 1.

## 3. Interfaces (new package content in `aksa_interfaces`)
- `MissionCommand.msg` on `/aksa/command`: `uint32 id`, `time stamp`, `uint8 type`, `uint32 target_id`,
  `uint8 apply` (NOW = force, AFTER_PASS = add to queue), `geometry_msgs/Point[] polygon`. Types: FOLLOW, CONTINUE_SEARCH, RETURN_HOME, SET_AREA
  (the proposal's "redirect to new area" and the advisor's "update the map shape" are the same
  command; the same type with an empty polygon resets to the default rectangle).
- `CommandAck.msg` on `/aksa/command_ack`: `uint32 command_id`, `time command_stamp`,
  `time ack_stamp`, `uint8 status` (ACCEPTED, REJECTED, DONE, FAILED), `string reason`.
  ACCEPTED is sent as soon as the command is validated; DONE when the effect is real (the plane
  is orbiting the target, the new polygon is the active plan, home reached).
  Reasons are plain text, e.g. "polygon edges cross", "unknown target id 7", "not in SEARCH".
- `MissionStatus.msg` on `/aksa/mission_status` (latched, 2 Hz): state, pass number, waypoint
  index and count, follow target id, active polygon, planner warnings (sharp vertices, short
  lanes, predicted overshoot), predicted outside depth.
- Response time = `ack_stamp - command_stamp` for ACCEPTED, and for DONE. Both are ROS wall time on
  the same host, since neither node uses sim time. Every command and ack is also written to a CSV
  (`mission_log.csv`), so the success rate and mean response time come from the file.
- Rules kept: timestamp 0 on everything for PX4; NaN for unused setpoint fields.

## 4. Command handling
| Command | In SEARCH | In FOLLOW | In RETURN |
|---|---|---|---|
| FOLLOW id | validate id (known track, human or animal), go to FOLLOW at once | switch target | go to FOLLOW |
| CONTINUE_SEARCH | ACCEPTED, no change | back to SEARCH, replan from the plane | back to SEARCH |
| RETURN_HOME | to RETURN | to RETURN | no change |
| SET_AREA, apply=NOW | validate, replan from the plane now | store it, applies when SEARCH resumes | same |
| SET_AREA, apply=AFTER_PASS | validate, keep the current path, new polygon takes over at the end of the pass | store it, applies when SEARCH resumes | same |
Rejected commands change nothing. A bad polygon is rejected with the validation message. A queued area
is shown in the status (`pending_polygon`); a second SET_AREA replaces the queued one (queue length 1).
ACCEPTED for a queued command means "stored"; DONE comes when it becomes the active plan.

## 5. Follow (needs checking before coding)
- Speed rule (user, 2026-12-02): target slower than the plane's minimum speed -> orbit; the centre
  of the circle is the target's predicted position (stationary: fixed, slow: drifts with the target's
  velocity, estimated from the last detections of the track). Target between the plane's minimum and
  maximum speed -> the plane flies at the target's speed and follows it. Target above the maximum ->
  the command is rejected with that reason.
- Speed facts (scenario files and ULog parameters): people move at 1 m/s, animals at 3 m/s. PX4:
  FW_AIRSPD_MIN 10, TRIM 15, MAX 20 m/s, stall 7; measured cruise 13.7 m/s. So all current targets
  are orbited. Matching a 10-20 m/s target would need real tests (nothing in the sim moves that fast).
- Configurable speed: parameters `search_speed` and `follow_speed` (default: PX4 trim, 15 m/s). Open: our
  position setpoints do not command speed today, so the way to set it (DO_CHANGE_SPEED or the airspeed
  setpoint) must be read from the PX4 source and tested.
- CAMERA PROBLEM (found by the user 2026-12-02, checked numerically): the cameras are fixed to the
  body and look straight down. In a coordinated turn the lift points to the centre of the circle,
  so the belly (and the camera axis) points AWAY from the centre, tilted by the bank angle
  atan(v^2 / (g R)). The target at the centre is then seen at atan(R / altitude) + bank from the camera
  axis. At 40 m altitude and 13.7 m/s: R = 25 m: 69 deg, R = 45 m: 71 deg, R = 80 m: 77 deg. The
  half field of view is only 40 deg across the wings (32 deg along the nose), so the target is OUT OF
  VIEW at every radius. (An earlier version of this file said R <= 57 m was enough; that ignored the
  bank and was wrong.) Body-fixed cameras cannot do FOLLOW.
- Consequence: a stabilised camera (gimbal) is needed for FOLLOW. At least a roll-compensating mount;
  a two-axis mount that points at the target would also allow any radius. It would also remove the
  tilt in the search turns (the horizon seen in the loiter orbit, and thinner coverage in turns).
  A gimbal changes: the plane model (camera joints, in the PX4 submodule like the camera edit), a
  controller that drives the joints from the plane's attitude (and the target), and perception's
  ground projection (it must use the real camera orientation, not the plane's attitude).
  Next step after step 1: a small feasibility test of a gimbal in Gazebo (see section 7).
- Altitude: stays at 40 m (user: "good, not sure"). With a gimbal the radius limit comes from the
  gimbal and the circle, not the field of view. Lower puts the plane closer to treetops (trees
  up to 10 m) and to the 20 m hills of aksa_forest_hills (altitude is fixed above the spawn point, so it
  does not follow the ground). Higher would allow bigger circles, but the target shrinks (about 10 px
  wide at 40 m; the classifier was trained at that scale). So 40 m is kept.
- How to command the circle is OPEN and must be read from the PX4 source first: (a) our own circular
  waypoints as Offboard position setpoints (works with what we already use), (b) DO_ORBIT (unknown on
  fixed-wing). Default plan: (a).
- Orbit detection quality is untested; part of the FOLLOW work is a test flight that checks whether the
  target stays detected while circling, for a person (1 m/s) and an animal (3 m/s).

## 6. RETURN
Not PX4 RTL: it may end in a landing (untested here). Plan: fly to the spawn point at search
altitude and orbit it with the same code as FOLLOW (R = 80 m is fine there).

## 7. Build order (each step tested before the next)
1. Message package changes + `mission_manager` that is behaviour-identical to coverage_planner
   (same flights as today), plus status topic and CSV log. Test: one flight, same result.
2. Command interface with acks for SET_AREA, CONTINUE_SEARCH, RETURN_HOME. Offline unit test of the
   state machine (no ROS), then a flight with commands sent from the command line.
3a. GIMBAL feasibility spike (Gazebo camera joints driven from our node, perception pose from the
   joint state). Decide with the user before FOLLOW.
3. FOLLOW orbit (after the PX4 check and the gimbal), flight test with a human target.
4. Latency / success-rate measurement over repeated commands; goes into `test_results/`.
5. ground_station (PyQt5) on top of the same topics.

## 8. Still open
1. How to set the plane's speed in Offboard (PX4 source check).
2. Orbit commanded as our own waypoints or as DO_ORBIT (PX4 source check).
3. What FOLLOW does when the target leaves the camera view or the track is withdrawn ("other"):
   keep orbiting the last known position (planned) and tell the operator through the status.
4. Default radius for the orbit (planned 45 m).
