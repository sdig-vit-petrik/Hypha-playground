#pragma once

// hypha port: the wrapper that lets a node of Autoware run on rclcpp or on agnocast is not here. What the core takes from it is the
// type of a message that a callback receives (`AUTOWARE_MESSAGE_CONST_SHARED_PTR(T)`): here a pointer to the message, which the cycle
// has in its step (UPSTREAM.md, "Stand-ins").

#include <rclcpp/rclcpp.hpp>

#define AUTOWARE_MESSAGE_CONST_SHARED_PTR(T) const T *
