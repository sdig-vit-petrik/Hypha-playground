#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("image_transport_decompressor")

#include "autoware_image_transport_decompressor/image_transport_decompressor_node.h"

#include "autoware/image_transport_decompressor/image_transport_decompressor.hpp"

#include <exception>
#include <utility>

namespace autoware_image_transport_decompressor {

void ImageTransportDecompressorNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

hypha::State ImageTransportDecompressorNode::step(const hypha::CycleTime&)
{
    for (const hypha::ViewPtr<CompressedImage>& compressed_image : this->input.samples()) {
        this->onCompressedImage(compressed_image);
    }
    return hypha::companions::stateOf(this->input, "image");
}

void ImageTransportDecompressorNode::onCompressedImage(const hypha::ViewPtr<CompressedImage>& compressed_image)
{
    namespace core = autoware::image_preprocessor::image_transport_decompressor;
    try {
        const cv_bridge::CvImage decoded =
            core::decode(compressed_image->header, compressed_image->format, compressed_image->data, this->encoding_);
        // The image of the decoder is written into a loan of the output (a message, without one).
        Image head;
        head.header = decoded.header;
        head.height = static_cast<uint32_t>(decoded.image.rows);
        head.width = static_cast<uint32_t>(decoded.image.cols);
        head.encoding = decoded.encoding;
        head.step = static_cast<uint32_t>(decoded.image.cols * decoded.image.elemSize());
        const size_t bytes = static_cast<size_t>(head.step) * decoded.image.rows;
        if (auto loan = this->output.loan(std::move(head), bytes)) {
            decoded.copyRows(reinterpret_cast<uint8_t*>(loan->data().data()));
            this->output.send(std::move(*loan), bytes);
            return;
        }
        Image message;
        decoded.toImageMsg(message);
        this->output.send(message);
    } catch (const std::exception& e) {
        HYPHA_LOG_ERROR("{}", e.what());
    }
}

}  // namespace autoware_image_transport_decompressor
