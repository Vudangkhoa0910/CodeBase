# Map status publish 
#------------------------------------------------------------------------------
#
# service
#   0: None
#   1: crossroads
#   2: Bump in the road
#   3: Barrier
#
# high_cmd
#   0: Go straight
#   1: Turn left 
#   -1: Turn right
#
#  width: Road width
#
#-------------------------------------------------------------------------------
std_msgs/Header header
uint8 service
int8 high_cmd
float32 width_of_path