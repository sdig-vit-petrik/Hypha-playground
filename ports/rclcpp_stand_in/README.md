# rclcpp_stand_in

Not a port (no CMakeLists.txt): what the ROS 2 cores of the ports take from `rclcpp` — a time stamp (`rclcpp::Time`, with its clock type),
a duration, the clock that says "now", a logger and the `RCLCPP_*` macros — on the SDK's time stamp (`builtin_interfaces::msg::Time` is its
`RosTime`) and on its log. `rclcpp/rclcpp.hpp` is the whole of it; `time.hpp`, `clock.hpp`, `logging.hpp` and `node.hpp` are the
names under which upstream's headers include it.

The ports share it, one header on one include path, because one program may hold several of them (the replay tests of `systems/autoware`):
two stand-ins of `rclcpp::Time` with the same name and different members are one class to the linker, which keeps one of their inline
functions. Written for the ports, not taken from `rclcpp`.
