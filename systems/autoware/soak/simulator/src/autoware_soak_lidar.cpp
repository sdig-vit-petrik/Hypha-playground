/// The soak_lidar process: one argument, the parameter file.
#include <hypha/hypha.h>

#include "soak_simulator/soak_lidar.h"

int main(int argc, char** argv)
{
    return hypha::runNode<soak_simulator::SoakLidar>(argc, argv, "soak_lidar");
}
