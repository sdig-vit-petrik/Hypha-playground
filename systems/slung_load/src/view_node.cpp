/// The slung_load_view process: one argument, the parameter file.
#include "slung_load/view.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::SlungLoadView>(argc, argv, "slung_load_view");
}
