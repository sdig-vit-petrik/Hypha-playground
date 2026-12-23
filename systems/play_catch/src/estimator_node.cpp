/// The aircraft_estimator process: one argument, the parameter file.
#include "play_catch/estimator.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::Estimator>(argc, argv, "aircraft_estimator");
}
