/// The flight_supervisor process: one argument, the parameter file.
#include "slung_load/supervisor.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::Supervisor>(argc, argv, "flight_supervisor");
}
