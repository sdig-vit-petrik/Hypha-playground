/// The soak_simulator process: one argument, the parameter file.
#include <hypha/hypha.h>

#include "soak_simulator/soak_simulator.h"

int main(int argc, char** argv)
{
    return hypha::runNode<soak_simulator::SoakSimulator>(argc, argv, "soak_simulator");
}
