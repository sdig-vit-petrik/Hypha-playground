/// The isuzu_adapter process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_system/isuzu_adapter.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_system::IsuzuAdapterNode>(argc, argv, "isuzu_adapter");
}
