# One climbable obstacle found by obstacle_detector, in the header frame of ObstacleArray.
uint32 id
string type                     # name from obstacles.yaml ("stairs", "terrain_triangles", ...) or "unknown"
# Centre of the chosen entry segment on the obstacle's face, at floor level.
# The pose's x-axis points INTO the obstacle (the crossing direction).
geometry_msgs/Pose entry_pose
float32 entry_width             # clear width of the entry segment (m)
float32 entry_step_height       # height of the first edge at the entry (m)
float32 face_width              # full width of the face the entry is on (m)
float32 depth                   # extent of the obstacle along the crossing direction (m)
float32 max_height              # highest point of the obstacle above the floor (m)
uint32 observations             # number of clouds this track was seen in
float32 type_share              # share of the track's type votes for its type (0-1; 0 = not given)
bool confirmed                  # seen often enough to act on
bool crossed                    # already crossed by crossing_manager
builtin_interfaces/Time last_seen
