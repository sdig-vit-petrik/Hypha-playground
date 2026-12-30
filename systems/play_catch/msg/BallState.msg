# The ball as the tracker has it.
std_msgs/Header header                       # the time of the estimate
bool flying
int32 flights                                # that it has been let go
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 deviation                            # of the position, m
float64 drag                                 # how much more the air slows it than the file of the world says, as a factor
# Where and when it comes down through the height of the waiting net, if it flies there.
bool meets
time meet_time
float64[2] meet_place                        # x, y
float64[3] meet_covariance                   # xx, xy, yy
