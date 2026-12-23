/// The slung_load_mission process: one argument, the parameter file.
#include "slung_load/mission.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::Mission>(argc, argv, "slung_load_mission");
}
