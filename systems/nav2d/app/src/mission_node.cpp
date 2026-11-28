/// The nav2d_mission process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "nav2d/mission.h"

int main(int argc, char** argv)
{
  return hypha::runNode<nav2d::Mission>(argc, argv, "nav2d_mission");
}
