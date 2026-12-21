# An order from the ground station to the mission_manager. The mission_manager answers with a CommandAck.

uint8 FOLLOW = 1            # follow target_id (human or animal): not implemented yet, rejected
uint8 CONTINUE_SEARCH = 2   # stop following / returning and search the area again
uint8 RETURN_HOME = 3       # fly to the spawn point and circle there (no landing)
uint8 SET_AREA = 4          # new search area = polygon; an empty polygon resets to the default rectangle

uint8 APPLY_NOW = 0         # SET_AREA: replan at once (force)
uint8 APPLY_AFTER_PASS = 1  # SET_AREA: finish the current pass first (add to the queue, length 1)

uint32 id                   # chosen by the sender, unique per sender; echoed in the ack
builtin_interfaces/Time stamp   # when the sender created the command (ROS wall clock); used for the response time
uint8 type
uint32 target_id            # FOLLOW: Detection.id
uint8 apply                 # SET_AREA: APPLY_NOW or APPLY_AFTER_PASS
geometry_msgs/Point[] polygon   # SET_AREA: vertices in NED metres (x north, y east), at least 3
