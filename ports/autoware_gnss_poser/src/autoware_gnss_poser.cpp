/// The gnss_poser process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_gnss_poser/gnss_poser_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_gnss_poser::GnssPoserNode>(argc, argv, "gnss_poser");
}
