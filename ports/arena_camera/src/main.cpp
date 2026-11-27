#include "arena_camera/arena_camera_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<arena_camera::ArenaCameraNode>(argc, argv, "arena_camera_node");
}
