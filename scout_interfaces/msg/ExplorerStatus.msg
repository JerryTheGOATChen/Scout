std_msgs/Header header

uint8 IDLE=0
uint8 EXPLORING=1
uint8 DONE=2       # no reachable frontier left
uint8 STOPPED=3    # stopped by request
uint8 FAILED=4

uint8 state
uint32 frontiers         # reachable frontiers after filtering
uint32 goals_sent
uint32 goals_failed
uint32 blacklisted
float32 known_area_m2    # free + occupied area in the costmap
bool has_goal
geometry_msgs/Point goal
float32 goal_utility
string message
