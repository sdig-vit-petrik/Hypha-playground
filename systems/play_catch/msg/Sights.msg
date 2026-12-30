# How far above the horizon of each aircraft its camera sees each of the others.
std_msgs/Header header                       # when the pictures were taken
float64[9] up                                # rad, from the first to the first, second and third, from the second to ...; 0 from one to itself
