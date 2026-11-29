/// The gyro_odometer process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_gyro_odometer/gyro_odometer_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_gyro_odometer::GyroOdometerNode>(argc, argv, "gyro_odometer");
}
