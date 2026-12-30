#include "soak_simulator/pictures.h"

#include <opencv2/imgcodecs.hpp>

#include <format>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace soak_simulator {

int64_t Pictures::beatsOf(const World& world, const CameraSet& cameras)
{
    if (world.round_ns % cameras.period_ns != 0) {
        throw hypha::ConfigError("soak_cameras: rendered pictures repeat with the scene, so camera.rate_hz needs a whole number of pictures in a round");
    }
    return world.round_ns / cameras.period_ns;
}

Pictures::Pictures(std::filesystem::path folder, const World& world, const CameraSet& cameras) : folder_(std::move(folder)), beats_(beatsOf(world, cameras))
{
    std::string   found;
    std::ifstream(folder_ / "scene.txt") >> found;
    const std::string wanted = std::format("{:016x}", sceneId(world, cameras));
    if (found.empty()) {
        throw hypha::ConfigError("soak_cameras: camera.pictures: no finished pictures in " + folder_.string() + " (render/render.py makes them)");
    }
    if (found != wanted) {
        throw hypha::ConfigError("soak_cameras: the pictures in " + folder_.string() + " show another scene, or are of other cameras or another rate: " + found + ", not " + wanted);
    }
    for (const CameraSet::Entry& entry : cameras.entries) {
        names_.push_back(entry.name);
        for (int64_t beat = 0; beat < beats_; ++beat) {
            const std::filesystem::path file = this->fileOf(names_.size() - 1, beat);
            std::error_code             error;
            if (std::filesystem::file_size(file, error) == 0 || error) {
                throw hypha::ConfigError("soak_cameras: camera.pictures: " + file.string() + " is missing or empty");
            }
        }
        const cv::Mat first = cv::imread(this->fileOf(names_.size() - 1, 0).string());
        if (first.size() != cv::Size(entry.camera.width, entry.camera.height)) {
            throw hypha::ConfigError("soak_cameras: the pictures of camera " + entry.name + " do not have the size of the camera");
        }
    }
}

std::filesystem::path Pictures::fileOf(size_t camera, int64_t beat) const
{
    return folder_ / std::format("{}_{:05}.jpg", names_[camera], beat);
}

void Pictures::read(size_t camera, int64_t beat, std::vector<uint8_t>& jpeg) const
{
    const std::filesystem::path file = this->fileOf(camera, (beat % beats_ + beats_) % beats_);
    std::ifstream               stream(file, std::ios::binary);
    jpeg.assign(std::istreambuf_iterator<char>(stream), {});
    if (!stream.good() && !stream.eof()) {
        jpeg.clear();
    }
    if (jpeg.empty()) {
        throw std::runtime_error("soak_cameras: cannot read " + file.string());
    }
}

}  // namespace soak_simulator
