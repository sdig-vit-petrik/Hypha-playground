#pragma once

// hypha port: rclcpp is not here; the headers of the core include rclcpp/rclcpp.hpp for rclcpp::Time and the node types
// they do not use. The stand-in of rclcpp/time.hpp (UPSTREAM.md, "Stand-ins").

#include <rclcpp/time.hpp>
