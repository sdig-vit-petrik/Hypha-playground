/// The formation_controller process: one argument, the parameter file.
#include "slung_load/formation_controller.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::FormationController>(argc, argv, "formation_controller");
}
