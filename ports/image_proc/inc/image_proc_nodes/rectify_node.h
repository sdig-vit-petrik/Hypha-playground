#pragma once

/// @file
/// RectifyNode: image_proc's rectify as a triggered cycle. Every image of `image` is rectified with the
/// calibration of `camera_info` and sent on `image_rect`.
/// - image: Arrivals, a trigger; each image is read where it arrived (a view).
/// - camera_info: Latest. The calibration of a camera does not change from frame to frame, so the newest one is used
///   with each image (upstream pairs each image with the info of its stamp: UPSTREAM.md, edit 2). Without one, an image is
///   dropped and logged.
/// - image_rect: the rectified rows, written by OpenCV into a loan of the output: no copy. A camera without distortion
///   is sent as it is (upstream publishes the input message), copied once into the loan.
/// - interpolation (parameter): the OpenCV flag, 1 = linear, as upstream.

#include <hypha/hypha.h>

#include <image_proc/rectify.hpp>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

namespace image_proc_nodes {

class RectifyNode final : public hypha::CycleNode
{
  public:
    using Image = sensor_msgs::Image;
    using CameraInfo = sensor_msgs::CameraInfo;

    Arrivals<hypha::View<Image>> image{
        *this, "image", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2)))};
    Latest<CameraInfo> camera_info{*this, "camera_info"};
    Output<Image> image_rect{
        *this, "image_rect", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "image_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    RectifyNode() : rectifier_(hypha::config().required<int>("interpolation", hypha::constraints::range(0, 4))) {}

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    void imageCb(const hypha::ViewPtr<Image>& image_msg);

    image_proc::Rectifier rectifier_;
};

}  // namespace image_proc_nodes
