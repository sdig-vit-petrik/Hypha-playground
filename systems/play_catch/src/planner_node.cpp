/// The catch_planner process: one argument, the parameter file.
#include "play_catch/planner.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::Planner>(argc, argv, "catch_planner");
}
