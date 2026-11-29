#pragma once

// hypha port: the time keeper of autoware_utils_debug measures the processing time of the functions of a node and publishes the tree
// of the times. The node here does not publish it (`publish_processing_time_detail` is not taken), so the core's
// `if (time_keeper_) ScopedTimeTrack(...)` never runs. The keeper that measures nothing is the one of the ground filter's stand-in: the
// same class under the same name, which one program (the replay tests of systems/autoware) must hold once (UPSTREAM.md, "Stand-ins").

#include "../../../autoware_ground_filter/inc/autoware_ground_filter/time_keeper.hpp"
