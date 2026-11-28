/// The ur5e_control process: one argument, the parameter file.
#include <hypha/hypha.h>

#include "ur5e_demo/ur5e_control.h"

int main(int argc, char** argv)
{
  return hypha::runNode<ur5e_demo::Ur5eControl>(argc, argv, "ur5e_control");
}
