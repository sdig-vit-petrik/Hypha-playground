/// The safety_watchdog process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "safety_watchdog/safety_watchdog.h"

int main(int argc, char** argv)
{
  return hypha::runNode<safety_watchdog::SafetyWatchdog>(argc, argv, "safety_watchdog");
}
