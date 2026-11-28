/// The amcl process: one optional argument, the parameter file. Upstream's `--run-from-bag` is
/// hypha play and hypha::testing::McapReplay; its SIGINT handler saved the pose to the parameter
/// server, which a parameter file has no counterpart of.
#include <hypha/hypha.h>

#include "amcl/amcl_node.h"

int main(int argc, char** argv)
{
  return hypha::runNode<amcl::AmclNode>(argc, argv, "amcl");
}
