/// The soak_cameras process: one argument, the parameter file.
#include <hypha/hypha.h>

#include "soak_simulator/soak_cameras.h"

int main(int argc, char** argv)
{
    return hypha::runNode<soak_simulator::SoakCameras>(argc, argv, "soak_cameras");
}
