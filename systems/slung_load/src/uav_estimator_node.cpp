/// The uav_estimator process: one argument, the parameter file.
#include "slung_load/uav_estimator.h"

int main(int argc, char** argv)
{
  return hypha::runNode<slung_load::UavEstimator>(argc, argv, "uav_estimator");
}
