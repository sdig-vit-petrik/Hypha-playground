// A cell of a grid. Upstream's base_local_planner/Position2DInt is a message of two int64 that is
// only used inside the planner and never published, so here it is the struct.
#ifndef BASE_LOCAL_PLANNER_POSITION2DINT_H_
#define BASE_LOCAL_PLANNER_POSITION2DINT_H_

#include <cstdint>

namespace base_local_planner {

struct Position2DInt
{
  int64_t x = 0;
  int64_t y = 0;
};

}  // namespace base_local_planner

#endif
