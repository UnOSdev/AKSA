# What the mission_manager is doing. Published about twice a second, latched.

std_msgs/Header header                    # stamp: wall clock (ROS time) of the node
string state                              # PREFLIGHT, SEARCH, FOLLOW, RETURN
uint32 pass_number                        # search pass, starts at 1
uint32 waypoint_index                     # waypoint being flown to, in the current pass
uint32 waypoint_count                     # waypoints in the current pass
bool area_queued                          # a new area waits for the end of the pass (or for CONTINUE_SEARCH)
geometry_msgs/Point[] polygon             # active search area, NED (x north, y east), z 0
float32 predicted_outside                 # m, worst predicted overshoot of the current pass (0 = none)
string[] warnings                         # corners and passes the plane cannot fly well, in plain text
uint32 follow_target                      # FOLLOW: Detection.id being followed, else 0
float32 target_north                      # FOLLOW: estimated target position now, NED m (NaN if none)
float32 target_east
float32 target_speed                      # FOLLOW: estimated target speed, m/s
float32 target_age                        # FOLLOW: seconds since the target was last reported by perception
