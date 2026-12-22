#pragma once

/// @file
/// Pictures: a folder with a rendered picture of each camera for each beat of a round of the scene. render/render.py makes it:
///   <camera>_<number of the beat, 5 digits>.jpg
///   scene.txt   the sceneId of what is in the pictures, written when all of them are there

#include "soak_simulator/camera_set.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace soak_simulator {

class Pictures
{
  public:
    /// @throws hypha::ConfigError when a picture is missing, or they are of another scene, other cameras or another rate.
    Pictures(std::filesystem::path folder, const World& world, const CameraSet& cameras);

    /// The JPEG of camera number @p camera at beat number @p beat, of any round. @throws std::runtime_error when it cannot be read any more.
    void read(size_t camera, int64_t beat, std::vector<uint8_t>& jpeg) const;

    /// The beats in a round. @throws hypha::ConfigError when it is not a whole number.
    static int64_t beatsOf(const World& world, const CameraSet& cameras);

  private:
    std::filesystem::path fileOf(size_t camera, int64_t beat) const;

    std::filesystem::path    folder_;
    std::vector<std::string> names_;  // of the cameras
    int64_t                  beats_;
};

}  // namespace soak_simulator
