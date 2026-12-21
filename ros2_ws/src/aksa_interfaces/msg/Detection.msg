# A confirmed target on the ground. The same id is sent again while the target stays in view,
# with updated position, label and confidence.

std_msgs/Header header                    # stamp: SIMULATION time of the latest sighting
uint32 id                                 # track number, unique while the node runs
string label                              # "human" or "animal"; "other" withdraws an id
                                          # that was reported before: drop it
float32 confidence                        # 0..1, mean classifier probability of the label
float32 north                             # m, PX4 local frame (NED, origin at the spawn point)
float32 east                              # m
uint32 hits                               # number of frames this target was seen in
sensor_msgs/CompressedImage thumbnail     # JPEG crop of the best RGB view
