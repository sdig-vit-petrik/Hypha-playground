/// The ball_tracker process: one argument, the parameter file.
#include "play_catch/tracker.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::Tracker>(argc, argv, "ball_tracker");
}
