/// The ekf_localizer process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_ekf_localizer/ekf_localizer_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_ekf_localizer::EkfLocalizerNode>(argc, argv, "ekf_localizer");
}
