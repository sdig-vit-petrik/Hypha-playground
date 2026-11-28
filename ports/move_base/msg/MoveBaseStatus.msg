# What upstream's MoveBaseAction carried over actionlib: the goal's status, its feedback and its
# result in one message, published in each step in which a goal is active and in the step in which
# one ends. A client matches the message to its goal by the `goal` it echoes.

std_msgs/Header header

# state: the status of the goal
uint8 IDLE = 0        # no goal; published once at the start
uint8 ACTIVE = 1      # being planned, driven or recovered
uint8 SUCCEEDED = 2   # reached ("Goal reached.")
uint8 ABORTED = 3     # given up: no plan, no control, oscillation, a goal with an invalid quaternion
uint8 PREEMPTED = 4   # replaced by a newer goal, or cancelled
uint8 state

# phase: what an ACTIVE goal is doing (upstream's PLANNING, CONTROLLING, CLEARING)
uint8 PLANNING = 0
uint8 CONTROLLING = 1
uint8 CLEARING = 2
uint8 phase

# the result text of upstream's setSucceeded / setAborted, or why the goal was preempted
string text

# the goal as it was given, and the pose of the robot (upstream's feedback, base_position) in the global frame
geometry_msgs/PoseStamped goal
geometry_msgs/PoseStamped base_position
