#pragma once

/// @file
/// ResizeNode: image_proc's resize as a triggered cycle. Every image of `image` is resized and sent on `image_out`
/// with the camera info of `camera_info` scaled with it on `camera_info_out`.
/// - image: Arrivals, a trigger; each image is read where it arrived (a view).
/// - camera_info: Latest, the newest calibration is scaled with each image (UPSTREAM.md, edit 2).
/// - image_out: the resized rows, written by OpenCV into a loan of the output: no copy.
/// - parameters: as upstream (interpolation, use_scale, scale_height, scale_width, height, width).

#include <hypha/hypha.h>

#include <image_proc/resize.hpp>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

namespace image_proc_nodes {

class ResizeNode final : public hypha::CycleNode
{
  public:
    using Image = sensor_msgs::Image;
    using CameraInfo = sensor_msgs::CameraInfo;

    Arrivals<hypha::View<Image>> image{
        *this, "image", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2)))};
    Latest<CameraInfo> camera_info{*this, "camera_info"};
    Output<Image> image_out{
        *this, "image_out", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "image_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<CameraInfo> camera_info_out{
        *this, "camera_info_out",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2)))};

    ResizeNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    void imageCb(const hypha::ViewPtr<Image>& image_msg);

    image_proc::ResizeParameters parameters_;
};

}  // namespace image_proc_nodes
