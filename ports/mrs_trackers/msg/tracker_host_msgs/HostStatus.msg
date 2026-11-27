# What the tracker_host reports in each step.
std_msgs/Header header

# The tracker whose command is sent, and every tracker the host holds.
string active_tracker
string[] trackers

mrs_msgs/TrackerStatus tracker_status

# The answer to the last command the host took from a topic, in place of a service response.
string last_command
bool last_success
string last_message
