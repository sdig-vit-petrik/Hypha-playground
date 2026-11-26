/// The hello_cycle process: one optional argument, the parameter file. runNode loads it,
/// constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "hello_cycle/hello_cycle.h"

int main(int argc, char** argv)
{
    return hypha::runNode<hello_cycle::HelloCycle>(argc, argv, "hello_cycle");
}
