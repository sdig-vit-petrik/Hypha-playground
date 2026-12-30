#pragma once

/// @file
/// CameraSet: the cameras of the parameter file, for the process that sends their pictures and for the tool that prints the scene for a renderer.

#include "soak_simulator/camera.h"
#include "soak_simulator/world.h"

#include <cstdint>
#include <string>
#include <vector>

namespace soak_simulator {

struct CameraSet
{
    struct Entry
    {
        std::string        name;
        std::string        frame;  ///< optical: z ahead, x right, y down
        Camera::Parameters camera;
    };

    int64_t            period_ns;     ///< of the pictures, all cameras at once
    int64_t            delay_ns;      ///< from the stamp of a picture to when it is sent
    int                jpeg_quality;  ///< 1 to 100
    std::vector<Entry> entries;       ///< never empty
};

/// @throws hypha::ConfigError for a value that is missing, or no camera at all.
CameraSet readCameraSet(const World& world);

/// A number that is another one for another scene or other cameras. It is made of places in whole centimetres, so that it does not depend on the
/// last bits of a sine, which differ from one C library to the next.
uint64_t sceneId(const World& world, const CameraSet& cameras);

}  // namespace soak_simulator
