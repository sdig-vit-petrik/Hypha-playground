/// The aircraft_controller process: one argument, the parameter file.
#include "play_catch/controller.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::Controller>(argc, argv, "aircraft_controller");
}
