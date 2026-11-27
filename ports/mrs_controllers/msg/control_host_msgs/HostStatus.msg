# What the control_host reports in each step.
std_msgs/Header header

# The controller whose output is sent (empty while none is active), and every controller the host holds.
string active_controller
string[] controllers

mrs_msgs/ControllerStatus controller_status

# The answer to the last command the host took from a topic, in place of a service response.
string last_command
bool last_success
string last_message
