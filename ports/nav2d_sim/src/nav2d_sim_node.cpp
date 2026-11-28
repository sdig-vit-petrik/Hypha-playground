/// The nav2d_sim process: one argument, the parameter file. runNode loads it, constructs the
/// plant, starts the clock-driving cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "nav2d_sim/nav2d_sim.h"

int main(int argc, char** argv)
{
  return hypha::runNode<nav2d_sim::Nav2dSim>(argc, argv, "nav2d_sim");
}
