#include "soak_probe/soak_probe_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<soak_probe::SoakProbe>(argc, argv, "soak_probe");
}
