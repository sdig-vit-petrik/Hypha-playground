/// The concatenate_and_time_sync process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_concatenate_and_time_sync/concatenate_and_time_sync_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_concatenate_and_time_sync::ConcatenateAndTimeSyncNode>(argc, argv, "concatenate_and_time_sync");
}
