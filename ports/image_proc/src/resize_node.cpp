#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("image_proc_resize")

#include "image_proc_nodes/resize_node.h"

#include "image_proc/image_mat.h"

#include <exception>
#include <utility>

namespace image_proc_nodes {

ResizeNode::ResizeNode()
{
    // The parameters of upstream's ResizeNode, with its names and defaults
    this->parameters_.interpolation = hypha::config().required<int>("interpolation", hypha::constraints::range(0, 4));
    this->parameters_.use_scale = hypha::config().required<bool>("use_scale");
    this->parameters_.scale_height = hypha::config().required<double>("scale_height", hypha::constraints::positive());
    this->parameters_.scale_width = hypha::config().required<double>("scale_width", hypha::constraints::positive());
    this->parameters_.height = hypha::config().required<int>("height");
    this->parameters_.width = hypha::config().required<int>("width");
}

void ResizeNode::setup(hypha::Node&)
{
    this->setTrigger(this->image);
}

hypha::State ResizeNode::step(const hypha::CycleTime&)
{
    for (const hypha::ViewPtr<Image>& image_msg : this->image.samples()) {
        this->imageCb(image_msg);
    }
    return hypha::companions::stateOf(this->image, "image", this->camera_info, "camera info");
}

void ResizeNode::imageCb(const hypha::ViewPtr<Image>& image_msg)
{
    if (!this->camera_info.has()) {
        HYPHA_LOG_ERROR("[image_cb] no camera info yet: the image of stamp {}.{} is dropped",
                        image_msg->header.stamp.secs, image_msg->header.stamp.nsecs);
        return;
    }
    try {
        const cv::Mat image = image_proc::matOf(*image_msg);
        const cv::Size size = image_proc::resizedSize(this->parameters_, image.rows, image.cols);
        Image head;
        head.header = image_msg->header;
        head.height = static_cast<uint32_t>(size.height);
        head.width = static_cast<uint32_t>(size.width);
        head.encoding = image_msg->encoding;
        head.is_bigendian = image_msg->is_bigendian;
        head.step = head.width * static_cast<uint32_t>(image.elemSize());
        const size_t bytes = static_cast<size_t>(head.step) * head.height;
        auto loan = this->image_out.loan(std::move(head), bytes);
        if (!loan) {
            HYPHA_LOG_ERROR("[image_cb] no loan for the resized image (status {})", static_cast<int>(loan.error().code));
            return;
        }
        uint8_t* const rows = reinterpret_cast<uint8_t*>(loan->data().data());
        cv::Mat scaled(size.height, size.width, image.type(), rows, loan->message().step);
        CameraInfo info = image_proc::resize(this->parameters_, image, this->camera_info.lastKnown(), scaled);
        if (scaled.data != rows) {
            HYPHA_LOG_ERROR("[image_cb] the resized image is not the size asked for: dropped");
            return;
        }
        info.header = image_msg->header;
        this->image_out.send(std::move(*loan), bytes);
        this->camera_info_out.send(info);
    } catch (const std::exception& e) {
        HYPHA_LOG_ERROR("[image_cb] {}", e.what());
    }
}

}  // namespace image_proc_nodes
