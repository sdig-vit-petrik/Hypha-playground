/// The catch_view process: one argument, the parameter file.
#include "play_catch/view.h"

int main(int argc, char** argv)
{
  return hypha::runNode<play_catch::CatchView>(argc, argv, "catch_view");
}
