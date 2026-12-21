# mission_manager step 1 (2026-12-02)
`mission_manager` (aksa_core) extends the coverage planner: same flight behaviour, plus a state (PREFLIGHT -> SEARCH once armed
in Offboard), `/aksa/mission_status` (aksa_interfaces/MissionStatus, latched, 2 Hz: state, pass, waypoint index/count, active polygon,
predicted overshoot, warnings) and `mission_log.csv` (state changes and passes; commands/acks come in step 2).
The launch file starts `mission_manager` instead of `coverage_planner` (the old node stays in the package).
Flight mm1 (default rectangle, world aksa_forest, perception on, 240 s scored): no failsafe; passes of 147 s and 132 s (earlier
rectangle flights ~134 s); perception 25 tracks, 0 false, all labelled correctly; status topic showed SEARCH, 12 waypoints, the rectangle.
