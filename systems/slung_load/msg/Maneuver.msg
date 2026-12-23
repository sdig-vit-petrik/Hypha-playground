# What the formation is to do. Everyone who flies it has the plans; this says which, and since when.
std_msgs/Header header
string plan                                  # the name of a plan, or empty: hover
time start                                   # of the plan
geometry_msgs/Point hover                    # where the load hovers, without a plan
