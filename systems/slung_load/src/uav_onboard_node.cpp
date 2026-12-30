/// The uav_onboard process: one argument, the parameter file.
#include "slung_load/uav_onboard.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::UavOnboard>(argc, argv, "uav_onboard");
}
