# The load and its four cables, estimated or true. World frame; cable i goes to aircraft i + 1.
std_msgs/Header header
geometry_msgs/Pose pose                      # of the load
geometry_msgs/Twist twist                    # of the load: linear in the world, angular in its own frame
float64 load_mass                            # kg
geometry_msgs/Vector3 wind                   # m/s, at the load
geometry_msgs/Vector3[4] cable_direction     # unit vector from the aircraft's hook to the load's
geometry_msgs/Vector3[4] cable_rate          # angular velocity, rad/s
float64[4] tension                           # N
