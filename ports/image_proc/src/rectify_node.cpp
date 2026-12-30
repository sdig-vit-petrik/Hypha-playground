#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("image_proc_rectify")

#include "image_proc_nodes/rectify_node.h"

#include "image_proc/image_mat.h"

#include <cstring>
#include <exception>
#include <utility>

namespace image_proc_nodes {

void RectifyNode::setup(hypha::Node&)
{
    this->setTrigger(this->image);
}

hypha::State RectifyNode::step(const hypha::CycleTime&)
{
    for (const hypha::ViewPtr<Image>& image_msg : this->image.samples()) {
        this->imageCb(image_msg);
    }
    return hypha::companions::stateOf(this->image, "image", this->camera_info, "camera info");
}

void RectifyNode::imageCb(const hypha::ViewPtr<Image>& image_msg)
{
    if (!this->camera_info.has()) {
        HYPHA_LOG_ERROR("[image_cb] no camera info yet: the image of stamp {}.{} is dropped",
                        image_msg->header.stamp.secs, image_msg->header.stamp.nsecs);
        return;
    }
    try {
        const cv::Mat image = image_proc::matOf(*image_msg);
        Image head;
        head.header = image_msg->header;
        head.height = image_msg->height;
        head.width = image_msg->width;
        head.encoding = image_msg->encoding;
        head.is_bigendian = image_msg->is_bigendian;
        head.step = image_msg->width * static_cast<uint32_t>(image.elemSize());
        const size_t bytes = static_cast<size_t>(head.step) * head.height;
        auto loan = this->image_rect.loan(std::move(head), bytes);
        if (!loan) {
            HYPHA_LOG_ERROR("[image_cb] no loan for the rectified image (status {})", static_cast<int>(loan.error().code));
            return;
        }
        // The result is written where the loan is: a matrix of its size and type is left where it is by OpenCV.
        uint8_t* const rows = reinterpret_cast<uint8_t*>(loan->data().data());
        cv::Mat rect(image.rows, image.cols, image.type(), rows, loan->message().step);
        switch (this->rectifier_.rectify(this->camera_info.lastKnown(), image, rect)) {
        case image_proc::RectifyResult::Uncalibrated:
            HYPHA_LOG_ERROR("[image_cb] the camera of '{}' is uncalibrated: its image is not rectified", image_msg->header.frame_id);
            return;
        case image_proc::RectifyResult::PassedAlong:
            for (int row = 0; row < image.rows; ++row) {
                std::memcpy(rows + row * loan->message().step, image.ptr(row), static_cast<size_t>(image.cols) * image.elemSize());
            }
            break;
        case image_proc::RectifyResult::Rectified:
            if (rect.data != rows) {
                // OpenCV allocated its own result (the size or type differs from the input's): copy it into the loan
                HYPHA_LOG_ERROR("[image_cb] the rectified image is not the size of the input: dropped");
                return;
            }
            break;
        }
        this->image_rect.send(std::move(*loan), bytes);
    } catch (const std::exception& e) {
        HYPHA_LOG_ERROR("[image_cb] {}", e.what());
    }
}

}  // namespace image_proc_nodes
