# What one aircraft is to fly: the path of the hook of its cable, world frame. It is in force from the stamp on, and
# until then the one before it is.
std_msgs/Header header
float64 step                                 # s between two knots
geometry_msgs/Vector3[] position             # with a cable that does not stretch
geometry_msgs/Vector3[] velocity
geometry_msgs/Vector3[] acceleration
geometry_msgs/Vector3[] pull                 # of the cable on the aircraft, N
