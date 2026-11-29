/// The isuzu_initializer process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_system/isuzu_initializer.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_system::IsuzuInitializerNode>(argc, argv, "isuzu_initializer");
}
