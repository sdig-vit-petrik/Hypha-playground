/// The move_base process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "move_base/move_base_node.h"

int main(int argc, char** argv)
{
  return hypha::runNode<move_base::MoveBaseNode>(argc, argv, "move_base");
}
