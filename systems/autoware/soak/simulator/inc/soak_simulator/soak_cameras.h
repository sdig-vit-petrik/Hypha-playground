#pragma once

/// @file
/// SoakCameras: the cameras of the vehicle in the World, as a cycle of its own, so that a picture never delays the GNSS/INS or the cloud.
///
/// At `camera.rate_hz`, all cameras at once and of the instant `camera.delay_ms` before the step, which is their stamp. For each of [[cameras]], with
/// its name as the end of the names of its ports:
///   out  image_<name>         the picture (Camera), as a JPEG
///   out  camera_info_<name>   its calibration, with the distortion of the picture
/// The pictures are drawn here, or, when `camera.pictures` names a folder, they are the ones that render/render.py has put there.
/// Once, latched:
///   out  tf_static            base_link to the optical frame of each camera

#include "soak_simulator/camera_set.h"
#include "soak_simulator/pictures.h"
#include "soak_simulator/world.h"

#include <hypha/hypha.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <tf2_msgs/TFMessage.h>

#include <cstdint>
#include <list>
#include <optional>
#include <string>
#include <vector>

namespace soak_simulator {

class SoakCameras final : public hypha::CycleNode
{
  public:
    struct Unit
    {
        Unit(hypha::Cycle& cycle, const std::string& name, std::string frame, const Camera::Parameters& parameters);

        std::string                                frame;  // optical: z ahead, x right, y down
        Camera                                     camera;
        sensor_msgs::CameraInfo                    calibration;
        hypha::Output<sensor_msgs::CompressedImage> image;
        hypha::Output<sensor_msgs::CameraInfo>      camera_info;
    };

    /// Reads the parameter file. @throws hypha::ConfigError for a value that is missing or that makes no road or no camera.
    SoakCameras();

    Output<tf2_msgs::TFMessage> tf_static{*this, "tf_static", latched, maxPayloadDynamic(4096)};

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    const Scene&     scene() const { return world_.scene; }
    std::list<Unit>& cameras() { return cameras_; }

  private:
    /// Finds what is round the vehicle at @p seen_ns, to draw it.
    void look(int64_t seen_ns);

    World                   world_;
    CameraSet               set_;
    Beat                    beat_;
    std::list<Unit>         cameras_;
    std::optional<Pictures> pictures_;
    std::vector<cv::Vec3b>  coats_;  // the colour of each thing
    bool                    announced_{false};  // the static transforms are sent

    // of the last pictures, kept for their memory
    GroundView                   ground_;
    std::vector<Box>             boxes_;
    std::vector<size_t>          owners_;
    std::vector<Paint>           paints_;
    sensor_msgs::CompressedImage message_;
};

}  // namespace soak_simulator
