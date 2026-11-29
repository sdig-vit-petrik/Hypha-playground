/// The image_transport_decompressor process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_image_transport_decompressor/image_transport_decompressor_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_image_transport_decompressor::ImageTransportDecompressorNode>(
        argc, argv, "image_transport_decompressor");
}
