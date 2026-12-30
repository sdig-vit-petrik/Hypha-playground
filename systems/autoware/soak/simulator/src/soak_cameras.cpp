#include "soak_simulator/soak_cameras.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <iterator>
#include <utility>

HYPHA_LOG_MODULE_INIT("soak_cameras")

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

/// The largest JPEG of a picture: the encoder stays far below the raw picture, whatever is in it.
uint64_t imageBound(const Camera::Parameters& p)
{
    return static_cast<uint64_t>(p.width) * static_cast<uint64_t>(p.height) * 3 + 1024;
}

sensor_msgs::CameraInfo calibrationOf(const Camera& camera, const std::string& frame)
{
    const Camera::Parameters& p = camera.parameters();
    sensor_msgs::CameraInfo   info;
    info.header.frame_id = frame;
    info.width = static_cast<uint32_t>(p.width);
    info.height = static_cast<uint32_t>(p.height);
    info.distortion_model = "plumb_bob";
    info.D = {p.k1, p.k2, 0.0, 0.0, 0.0};
    info.K = {p.focal, 0.0, camera.centreX(), 0.0, p.focal, camera.centreY(), 0.0, 0.0, 1.0};
    info.R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.P = {p.focal, 0.0, camera.centreX(), 0.0, 0.0, p.focal, camera.centreY(), 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
}

/// The colour of a thing, always the same.
cv::Vec3b coatOf(Kind kind, uint64_t dice)
{
    const auto pick = [dice](const auto& colours) { return colours[dice % std::size(colours)]; };
    static const cv::Vec3b cars[] = {{40, 40, 190}, {190, 110, 40}, {225, 225, 225}, {50, 50, 50}, {150, 150, 155}, {60, 120, 50}};
    static const cv::Vec3b houses[] = {{140, 175, 205}, {120, 140, 180}, {170, 185, 190}, {110, 125, 150}, {150, 160, 200}};
    static const cv::Vec3b coats[] = {{120, 60, 40}, {50, 50, 160}, {60, 60, 60}, {90, 140, 60}, {30, 150, 200}};
    switch (kind) {
        case Kind::CAR: return pick(cars);
        case Kind::TRUCK: return {70, 130, 200};
        case Kind::BUS: return {40, 70, 200};
        case Kind::BICYCLE:
        case Kind::PEDESTRIAN: return pick(coats);
        case Kind::TREE: return {60, 120, 70};
        case Kind::FIXTURE: break;
    }
    return pick(houses);
}

/// What part number @p part of @p thing looks like (Scene::boxes).
Look lookOf(const Thing& thing, size_t part)
{
    switch (thing.kind) {
        case Kind::CAR: return part == 0 ? Look::BODY : part == 2 ? Look::CABIN : Look::PLAIN;
        case Kind::TRUCK: return part == 0 ? Look::CABIN : Look::BODY;
        case Kind::BUS: return Look::BUS;
        case Kind::PEDESTRIAN: return Look::PERSON;
        case Kind::BICYCLE: return part == 1 ? Look::PERSON : Look::PLAIN;
        case Kind::TREE: break;
        case Kind::FIXTURE: return thing.height > 5.0 && std::min(thing.length, thing.width) > 5.0 ? Look::HOUSE : Look::PLAIN;
    }
    return Look::PLAIN;
}

}  // namespace

SoakCameras::Unit::Unit(hypha::Cycle& cycle, const std::string& name, std::string optical, const Camera::Parameters& parameters)
    : frame(std::move(optical)),
      camera(parameters),
      calibration(calibrationOf(camera, frame)),
      image(cycle, "image_" + name, hypha::maxPayloadDynamic(imageBound(parameters))),
      camera_info(cycle, "camera_info_" + name, hypha::maxPayloadDynamic(4096))
{
}

SoakCameras::SoakCameras() : world_(readWorld()), set_(readCameraSet(world_)), beat_(set_.period_ns, SENSOR_STEP_NS)
{
    for (const CameraSet::Entry& entry : set_.entries) {
        checked([&] {
            cameras_.emplace_back(*this, entry.name, entry.frame, entry.camera);
            return true;
        });
    }
    if (const auto folder = config("camera").optional<std::string>("pictures", constraints::nonempty())) {
        pictures_.emplace(*folder, world_, set_);
    }
    for (size_t i = 0; i < world_.scene.things().size(); ++i) {
        coats_.push_back(coatOf(world_.scene.things()[i].kind, mix(i)));
    }
}

void SoakCameras::setup(hypha::Node&)
{
    this->setRate(hypha::Hz(1e9 / static_cast<double>(SENSOR_STEP_NS)));
}

hypha::State SoakCameras::step(const hypha::CycleTime& time)
{
    if (!announced_) {
        announced_ = true;
        tf2_msgs::TFMessage message;
        for (const Unit& unit : cameras_) {
            const Camera::Parameters& p = unit.camera.parameters();
            // the axes of the picture: ahead is z, right is x, down is y
            message.transforms.push_back(mountOf(world_.base_frame, unit.frame, {p.x, p.y, p.z}, product(attitudeOf(p.yaw), quaternion(-0.5, 0.5, -0.5, 0.5))));
            message.transforms.back().header.stamp = time.stamp;
        }
        tf_static.send(message);
    }
    if (!beat_.due(worldTime(time))) {
        return hypha::ready();
    }
    const hypha_msgs::RosTime stamp = hypha::toRosTime(time.now - hypha::Duration::fromNanos(set_.delay_ns));
    if (!pictures_.has_value()) {
        this->look(worldTime(time) - set_.delay_ns);
    }
    size_t number = 0;
    for (Unit& unit : cameras_) {
        message_.header.stamp = stamp;
        message_.header.frame_id = unit.frame;
        message_.format = "bgr8; jpeg compressed bgr8";
        if (pictures_.has_value()) {
            pictures_->read(number++, beat_.number(), message_.data);
        } else {
            cv::imencode(".jpg", unit.camera.draw(ground_, boxes_, paints_), message_.data, {cv::IMWRITE_JPEG_QUALITY, set_.jpeg_quality});
        }
        unit.calibration.header.stamp = stamp;
        unit.camera_info.send(unit.calibration);  // before the picture: the rectification takes the newest one when a picture arrives
        unit.image.send(message_);
    }
    return hypha::ready();
}

void SoakCameras::look(int64_t seen_ns)
{
    ground_ = GroundView(world_.scene.terrain(), world_.scene.ego(seen_ns));
    world_.scene.boxes(seen_ns, boxes_, owners_);
    paints_.clear();
    for (size_t i = 0, part = 0; i < boxes_.size(); ++i) {
        part = i > 0 && owners_[i] == owners_[i - 1] ? part + 1 : 0;
        paints_.push_back({coats_[owners_[i]], lookOf(world_.scene.things()[owners_[i]], part)});
    }
}

}  // namespace soak_simulator
