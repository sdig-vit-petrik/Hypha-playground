/// The catch_sim process: one argument, the parameter file.
#include "play_catch/catch_sim.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::CatchSim>(argc, argv, "catch_sim");
}
