#pragma once

/// @file
/// ImageTransportDecompressorNode: the image_transport_decompressor of Autoware as a triggered cycle.
/// Every compressed image of `input` is decoded by the upstream core and sent as a raw image on
/// `output`, with the header of the input.
/// - input: Arrivals, a trigger. Each image is read where it arrived (a view), and decoded from there.
/// - output: the decoded rows, written into a loan of the output: the one copy of the node is from the
///   decoder's image to the loan. An image that cannot be decoded is logged and nothing is sent.
/// - encoding (parameter): "default", "rgb8" or "bgr8", as upstream.

#include <hypha/hypha.h>

#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Image.h>

#include <string>

namespace autoware_image_transport_decompressor {

class ImageTransportDecompressorNode final : public hypha::CycleNode
{
  public:
    using CompressedImage = sensor_msgs::CompressedImage;
    using Image = sensor_msgs::Image;

    Arrivals<hypha::View<CompressedImage>> input{
        *this, "input", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2)))};
    // one output for each image of a step: the bound of the queue
    Output<Image> output{
        *this, "output", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "image_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    ImageTransportDecompressorNode()
    : encoding_(hypha::config().required<std::string>("encoding"))
    {
    }

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    /// Decodes one image and sends it (upstream's onCompressedImage).
    void onCompressedImage(const hypha::ViewPtr<CompressedImage>& compressed_image);

    std::string encoding_;
};

}  // namespace autoware_image_transport_decompressor
