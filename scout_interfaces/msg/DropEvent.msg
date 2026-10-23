# A line sensor saw the floor disappear (or turn dark), classified by the
# safety supervisor using the IMU and what the robot was doing.
std_msgs/Header header   # when the drop was first seen

uint8 CLIFF=0      # analog sensors read VOID while driving: a drop-off
uint8 TAPE=1       # analog sensors read LINE: a tape boundary
uint8 BOUNDARY=2   # digital sensors read DARK: drop-off or tape
uint8 LIFTED=3     # the robot was picked up

uint8 kind
bool[5] sensors    # which sensors triggered (BaseState order)
