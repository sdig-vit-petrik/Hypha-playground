/// The uav_controller process: one argument, the parameter file.
#include "slung_load/uav.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::Uav>(argc, argv, "uav_controller");
}
