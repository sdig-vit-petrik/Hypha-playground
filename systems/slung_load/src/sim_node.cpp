/// The slung_load_sim process: one argument, the parameter file.
#include "slung_load/sim.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::SlungLoadSim>(argc, argv, "slung_load_sim");
}
