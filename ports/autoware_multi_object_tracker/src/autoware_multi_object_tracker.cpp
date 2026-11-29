/// The multi_object_tracker process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_multi_object_tracker/multi_object_tracker_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_multi_object_tracker::MultiObjectTrackerNode>(argc, argv, "multi_object_tracker");
}
