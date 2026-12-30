/// The formation_mpc process: one argument, the parameter file.
#include "slung_load/mpc.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::Mpc>(argc, argv, "formation_mpc");
}
