# Answer of the mission_manager to a MissionCommand. One command gets an ACCEPTED or REJECTED first,
# and later, for accepted ones, DONE or FAILED. ack_stamp - command_stamp is the response time.

uint8 ACCEPTED = 0          # understood and valid; now being carried out (or stored, for a queued area)
uint8 REJECTED = 1          # not carried out, see reason; nothing changed
uint8 DONE = 2              # the effect is real (new plan active, plane circling home, ...)
uint8 FAILED = 3            # was accepted but could not be completed, see reason

uint32 command_id
uint8 command_type
builtin_interfaces/Time command_stamp
builtin_interfaces/Time ack_stamp   # ROS wall clock of the mission_manager
uint8 status
string reason               # plain text for REJECTED and FAILED
