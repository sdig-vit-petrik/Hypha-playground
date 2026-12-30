#include "soak_simulator/soak_lidar.h"

#include <hypha/message_size.h>

#include <cstddef>
#include <numbers>

HYPHA_LOG_MODULE_INIT("soak_lidar")

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

constexpr double kDegree = std::numbers::pi / 180.0;

Lidar readLidar(double range)
{
    const hypha::ConfigView table = config("lidar");
    Lidar::Parameters       p{};
    p.x = table.required<double>("x");
    p.y = table.required<double>("y");
    p.z = table.required<double>("z");
    p.channels = table.required<uint32_t>("channels");
    p.azimuth_steps = table.required<uint32_t>("azimuth_steps");
    p.elevation_min = table.required<double>("elevation_min_deg") * kDegree;
    p.elevation_max = table.required<double>("elevation_max_deg") * kDegree;
    p.range_min = table.required<double>("range_min");
    p.range_max = range;
    p.range_stddev = table.required<double>("range_stddev");
    return Lidar(p);
}

sensor_msgs::PointField field(const std::string& name, uint32_t offset, uint8_t datatype)
{
    sensor_msgs::PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = datatype;
    field.count = 1;
    return field;
}

uint8_t labelOf(Kind kind)
{
    using Classification = autoware_perception_msgs::ObjectClassification;
    switch (kind) {
        case Kind::CAR: return Classification::CAR;
        case Kind::TRUCK: return Classification::TRUCK;
        case Kind::BUS: return Classification::BUS;
        case Kind::BICYCLE: return Classification::BICYCLE;
        case Kind::PEDESTRIAN: return Classification::PEDESTRIAN;
        case Kind::FIXTURE:
        case Kind::TREE: break;
    }
    return Classification::UNKNOWN;
}

/// The id of a thing: the same in every message and every run with the seed. A UUID of version 4.
unique_identifier_msgs::UUID idOf(uint64_t seed, size_t thing)
{
    unique_identifier_msgs::UUID id;
    const uint64_t               halves[2] = {mix(mix(seed) + 2 * thing), mix(mix(seed) + 2 * thing + 1)};
    static_assert(sizeof(halves) == 16);
    for (size_t i = 0; i < 16; ++i) {
        id.uuid[i] = static_cast<uint8_t>(halves[i / 8] >> (8 * (i % 8)));
    }
    id.uuid[6] = static_cast<uint8_t>((id.uuid[6] & 0x0FU) | 0x40U);
    id.uuid[8] = static_cast<uint8_t>((id.uuid[8] & 0x3FU) | 0x80U);
    return id;
}

}  // namespace

sensor_msgs::PointCloud2 SoakLidar::cloudHead() const
{
    using Field = sensor_msgs::PointField;
    sensor_msgs::PointCloud2 head;
    head.header.frame_id = world_.base_frame;
    head.height = 1;
    head.fields = {field("x", offsetof(LidarPoint, x), Field::FLOAT32),
                   field("y", offsetof(LidarPoint, y), Field::FLOAT32),
                   field("z", offsetof(LidarPoint, z), Field::FLOAT32),
                   field("intensity", offsetof(LidarPoint, intensity), Field::UINT8),
                   field("return_type", offsetof(LidarPoint, return_type), Field::UINT8),
                   field("channel", offsetof(LidarPoint, channel), Field::UINT16)};
    head.is_bigendian = 0;
    head.point_step = sizeof(LidarPoint);
    head.is_dense = 1;
    return head;
}

uint64_t SoakLidar::cloudBound() const
{
    return hypha::serializedSize(this->cloudHead(), lidar_.maxPoints() * sizeof(LidarPoint));
}

uint64_t SoakLidar::objectsBound() const
{
    // every thing in one message, each with one classification and no footprint
    autoware_perception_msgs::TrackedObject object;
    object.classification.resize(1);
    autoware_perception_msgs::TrackedObjects all;
    all.header.frame_id = world_.map_frame;
    all.objects.assign(world_.scene.things().size(), object);
    return hypha::serializedSize(all);
}

SoakLidar::SoakLidar()
    : world_(readWorld()),
      lidar_(checked([this] { return readLidar(world_.range); })),
      beat_(periodOf(config("lidar"), "rate_hz"), SENSOR_STEP_NS),
      delay_(hypha::Duration::fromNanos(int64_t{config("lidar").required<uint32_t>("delay_ms", constraints::range(0, 10000))} * 1'000'000)),
      visible_points_(config("lidar").required<uint32_t>("visible_points", constraints::range(1, 1000000))),
      cloud_head_(this->cloudHead())
{
}

void SoakLidar::setup(hypha::Node&)
{
    this->setRate(hypha::Hz(1e9 / static_cast<double>(SENSOR_STEP_NS)));
    HYPHA_LOG_INFO("{} things, at most {} points a cloud", world_.scene.things().size(), lidar_.maxPoints());
}

hypha::State SoakLidar::step(const hypha::CycleTime& time)
{
    if (!beat_.due(worldTime(time))) {
        return hypha::ready();
    }
    // what the lidar saw then
    const hypha_msgs::RosTime stamp = hypha::toRosTime(time.now - delay_);
    const int64_t             seen_ns = worldTime(time) - delay_.nanos();
    const GroundView          ground(world_.scene.terrain(), world_.scene.ego(seen_ns));
    world_.scene.boxes(seen_ns, boxes_, owners_);
    hits_.resize(boxes_.size());

    // The points are written in place, into a loan of the output (memory of its own when no slot is free).
    const Noise noise(world_.seed, Stream::LIDAR, seen_ns);
    cloud_head_.header.stamp = stamp;
    static_cast<void>(cloud.sendInPlace(cloud_head_, lidar_.maxPoints() * sizeof(LidarPoint), [&](hypha::Loan<sensor_msgs::PointCloud2>& loan) {
        const size_t points = lidar_.cast(ground, boxes_, noise, loan.data(), hits_);
        loan.message().width = static_cast<uint32_t>(points);
        loan.message().row_step = static_cast<uint32_t>(points * sizeof(LidarPoint));
        return points * sizeof(LidarPoint);
    }));

    thing_hits_.assign(world_.scene.things().size(), 0);
    for (size_t i = 0; i < boxes_.size(); ++i) {
        thing_hits_[owners_[i]] += hits_[i];
    }
    autoware_perception_msgs::TrackedObjects objects;
    objects.header.stamp = stamp;
    objects.header.frame_id = world_.map_frame;
    for (size_t i = 0; i < world_.scene.things().size(); ++i) {
        const std::optional<Motion> at = world_.scene.motion(i, seen_ns);
        if (!at.has_value() || thing_hits_[i] < visible_points_) {
            continue;
        }
        const Thing&                            thing = world_.scene.things()[i];
        const Motion&                           motion = *at;
        autoware_perception_msgs::TrackedObject object;
        object.object_id = idOf(world_.seed, i);
        object.existence_probability = 1.0F;
        object.classification.resize(1);
        object.classification[0].label = labelOf(thing.kind);
        object.classification[0].probability = 1.0F;
        auto& kinematics = object.kinematics;
        kinematics.pose_with_covariance.pose.position.x = motion.x;
        kinematics.pose_with_covariance.pose.position.y = motion.y;
        kinematics.pose_with_covariance.pose.position.z = world_.scene.terrain().height(motion.x, motion.y) + thing.height / 2.0;  // the centre
        kinematics.pose_with_covariance.pose.orientation = attitudeOf(motion.heading);
        kinematics.twist_with_covariance.twist.linear.x = motion.speed;
        kinematics.twist_with_covariance.twist.angular.z = motion.yaw_rate;
        kinematics.acceleration_with_covariance.accel.linear.x = motion.acceleration;
        kinematics.orientation_availability = autoware_perception_msgs::TrackedObjectKinematics::AVAILABLE;
        kinematics.is_stationary = thing.moves() ? 0 : 1;
        object.shape.type = autoware_perception_msgs::Shape::BOUNDING_BOX;
        object.shape.dimensions.x = thing.length;
        object.shape.dimensions.y = thing.width;
        object.shape.dimensions.z = thing.height;
        objects.objects.push_back(object);
    }
    truth_objects.send(objects);
    return hypha::ready();
}

}  // namespace soak_simulator
