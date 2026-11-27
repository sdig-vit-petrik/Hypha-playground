#pragma once

// The node of arena_camera_ros: init() and spin() of ArenaCameraNode and the loop of main.cpp,
// on one worker thread that owns the camera and the two publishers.

#include <hypha/hypha.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

#include <optional>
#include <stop_token>
#include <thread>

#include "arena_camera/arena_device.h"
#include "arena_camera/camera_parameter.h"

namespace arena_camera {

class ArenaCameraNode final : public hypha::ApplicationNode
{
  public:
    // The bus is not joined yet: read and check the parameters.
    ArenaCameraNode();

    // The worker ends as soon as it is asked to (every wait of it does), and closes the camera.
    ~ArenaCameraNode() override;

    void setup(hypha::Node& node) override;
    void started(hypha::Node& node) override;

  private:
    // main.cpp: init, then spin at the frame rate until the stop.
    void run(std::stop_token stop);

    // init(): waits for the camera, writes its settings and starts it.
    bool init(ArenaDevice& device, std::stop_token stop);
    bool waitForCamera(ArenaDevice& device, std::stop_token stop);

    // One turn of the loop: reconnects a camera that was removed, grabs and publishes an image
    // when someone listens.
    // @return False when the worker has to end: a camera that does not come back.
    bool spin(ArenaDevice& device, std::stop_token stop);

    bool nobodyListens() const;
    // Grabs an image into the image publisher's slot and publishes it with its CameraInfo.
    // @return False when the camera gave no image.
    bool grabAndPublish(ArenaDevice& device);
    void publishInfo(const hypha_msgs::RosTime& stamp);

    CameraParameter                        parameter_;
    std::optional<sensor_msgs::CameraInfo> calibration_;
    uint64_t                               image_max_bytes_;

    hypha::Publisher<sensor_msgs::Image>      image_raw_;
    hypha::Publisher<sensor_msgs::CameraInfo> camera_info_;

    // What the worker publishes: the image's fields without its pixels, and its CameraInfo,
    // kept between frames.
    sensor_msgs::Image      image_;
    sensor_msgs::CameraInfo info_;

    // Declared last: it ends first.
    std::jthread worker_;
};

}  // namespace arena_camera
