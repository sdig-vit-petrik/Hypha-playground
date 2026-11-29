/// The lvx_client replay process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "applanix_driver_replay/lvx_client_replay_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<applanix_driver_replay::LvxClientReplayNode>(argc, argv, "lvx_client");
}
