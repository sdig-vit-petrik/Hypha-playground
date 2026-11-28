/// The ur5e_sim process: one argument, the parameter file.
#include <hypha/hypha.h>

#include "ur5e_demo/ur5e_sim.h"

int main(int argc, char** argv)
{
  return hypha::runNode<ur5e_demo::Ur5eSim>(argc, argv, "ur5e_sim");
}
