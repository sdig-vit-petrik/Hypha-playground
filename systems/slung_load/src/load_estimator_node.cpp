/// The load_estimator process: one argument, the parameter file.
#include "slung_load/load_estimator.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::LoadEstimator>(argc, argv, "load_estimator");
}
