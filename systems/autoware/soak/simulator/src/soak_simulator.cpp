#include "soak_simulator/soak_simulator.h"

#include <hypha/message_size.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <utility>

HYPHA_LOG_MODULE_INIT("soak_simulator")

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

constexpr double kDegree = std::numbers::pi / 180.0;
constexpr double kGravity = 9.80665;  // [m/s^2]

/// The variance of what the sensor does not observe, as the Applanix client sends it.
constexpr double kUnobserved = 10000.0;

/// @p make(), or a ConfigError with what the route, the scene or the lidar refused.
template <typename Make>
auto checked(Make&& make)
{
    try {
        return make();
    } catch (const std::invalid_argument& error) {
        throw hypha::ConfigError(std::string("soak_simulator: ") + error.what());
    }
}

int64_t periodOf(const std::string& rate)
{
    return std::llround(1e9 / config("rates").required<double>(rate, constraints::range(0.1, 1000.0)));
}

Route readRoute()
{
    const hypha::ConfigView table = config("route");
    Route::Parameters       p;
    p.lap_ns = std::llround(table.required<double>("lap_s", constraints::range(1.0, 86400.0)) * 1e9);
    p.center_x = table.required<double>("center_x", constraints::range(-1e5, 1e5));
    p.center_y = table.required<double>("center_y", constraints::range(-1e5, 1e5));
    for (const auto& [key, harmonics] : {std::pair{"x_cos", &p.x_cos}, {"x_sin", &p.x_sin}, {"y_cos", &p.y_cos}, {"y_sin", &p.y_sin}}) {
        *harmonics = table.required<std::vector<double>>(key, constraints::range(-1e5, 1e5));
    }
    p.speed_variation = table.required<double>("speed_variation");
    p.speed_waves = table.required<int>("speed_waves");
    return Route(std::move(p));
}

Scene readScene()
{
    std::vector<Thing> things;
    const auto         read = [&things](const hypha::ConfigView& entry, const Lane& lane, bool vehicle) {
        things.push_back({lane, entry.required<double>("length"), entry.required<double>("width"), entry.required<double>("height"), vehicle});
    };
    for (const hypha::ConfigView& entry : config().list("vehicles")) {
        read(entry,
             {entry.required<double>("offset"), entry.required<int>("laps", constraints::range(-10, 10)),
              entry.required<double>("phase", constraints::range(0.0, 1.0))},
             true);
    }
    for (const hypha::ConfigView& entry : config().list("fixtures")) {
        read(entry, {entry.required<double>("offset"), 0, entry.required<double>("phase", constraints::range(0.0, 1.0))}, false);
    }
    return Scene(readRoute(), std::move(things));
}

Lidar readLidar()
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
    p.range_max = table.required<double>("range_max");
    p.range_stddev = table.required<double>("range_stddev");
    return Lidar(p);
}

GeographicLib::LocalCartesian readProjection()
{
    const hypha::ConfigView table = config("map_origin");
    return GeographicLib::LocalCartesian(table.required<double>("latitude", constraints::range(-90.0, 90.0)),
                                         table.required<double>("longitude", constraints::range(-180.0, 180.0)),
                                         table.required<double>("altitude", constraints::range(-1e4, 1e4)));
}

std::string readFrame(const std::string& key)
{
    return config("frames").required<std::string>(key, constraints::nonempty());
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

geometry_msgs::Quaternion quaternion(double yaw)
{
    geometry_msgs::Quaternion q;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin(yaw / 2.0);
    q.w = std::cos(yaw / 2.0);
    return q;
}

/// The heading @p yaw of a level vehicle as a sensor measures it: with small rotations about the three axes of the vehicle, numbers @p first to
/// @p first + 2 of @p noise.
geometry_msgs::Quaternion measured(double yaw, const Noise& noise, uint64_t first, double stddev)
{
    const double x = stddev * noise.normal(first) / 2.0;
    const double y = stddev * noise.normal(first + 1) / 2.0;
    const double z = stddev * noise.normal(first + 2) / 2.0;
    const double scale = 1.0 / std::sqrt(1.0 + x * x + y * y + z * z);
    const double c = std::cos(yaw / 2.0) * scale;
    const double s = std::sin(yaw / 2.0) * scale;
    geometry_msgs::Quaternion q;
    q.x = c * x - s * y;
    q.y = c * y + s * x;
    q.z = c * z + s;
    q.w = c - s * z;
    return q;
}

/// The three equal variances of a 3 x 3 covariance.
template <typename Covariance>
void setDiagonal(Covariance& covariance, double stddev)
{
    covariance[0] = covariance[4] = covariance[8] = stddev * stddev;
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

sensor_msgs::PointCloud2 SoakSimulator::cloudHead()
{
    using Field = sensor_msgs::PointField;
    sensor_msgs::PointCloud2 head;
    head.header.frame_id = readFrame("base");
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

uint64_t SoakSimulator::cloudBound()
{
    return hypha::serializedSize(cloudHead(), checked(readLidar).maxPoints() * sizeof(LidarPoint));
}

uint64_t SoakSimulator::objectsBound()
{
    // every thing in one message, each with one classification and no footprint
    autoware_perception_msgs::TrackedObject object;
    object.classification.resize(1);
    autoware_perception_msgs::TrackedObjects all;
    all.header.frame_id = readFrame("map");
    all.objects.assign(config().list("vehicles").size() + config().list("fixtures").size(), object);
    return hypha::serializedSize(all);
}

SoakSimulator::Deviations SoakSimulator::readDeviations()
{
    const auto read = [](const char* table, const char* key) { return config(table).required<double>(key, constraints::nonNegative()); };
    Deviations d{};
    d.position = read("gnss", "position_stddev");
    d.orientation = read("gnss", "orientation_stddev");
    d.speed = read("twist", "speed_stddev");
    d.turn = read("twist", "yaw_rate_stddev");
    d.imu_orientation = read("imu", "orientation_stddev");
    d.imu_angular_velocity = read("imu", "angular_velocity_stddev");
    d.imu_linear_acceleration = read("imu", "linear_acceleration_stddev");
    return d;
}

SoakSimulator::SoakSimulator()
    : map_frame_(readFrame("map")),
      base_frame_(readFrame("base")),
      gnss_frame_(readFrame("gnss")),
      step_ns_(periodOf("navigation_hz")),
      cloud_ns_(periodOf("lidar_hz")),
      cloud_delay_(hypha::Duration::fromNanos(int64_t{config("lidar").required<uint32_t>("delay_ms", constraints::range(0, 10000))} * 1'000'000)),
      seed_(config().required<uint32_t>("seed")),
      deviations_(readDeviations()),
      antenna_(config("gnss").required<std::array<double, 3>>("position", constraints::range(-100.0, 100.0))),
      projection_(readProjection()),
      scene_(checked(readScene)),
      lidar_(checked(readLidar)),
      visible_points_(config("lidar").required<uint32_t>("visible_points", constraints::range(1, 1000000))),
      cloud_head_(cloudHead())
{
    if (cloud_ns_ < step_ns_) {
        throw hypha::ConfigError("soak_simulator: the lidar turns once a step at most: rates.lidar_hz is above rates.navigation_hz");
    }
}

void SoakSimulator::setup(hypha::Node&)
{
    this->setRate(hypha::Hz(1e9 / static_cast<double>(step_ns_)));
}

hypha::State SoakSimulator::step(const hypha::CycleTime& time)
{
    if (!start_.has_value()) {
        start_ = time.now;
        this->sendStatic(time);
        HYPHA_LOG_INFO("the drive starts: a lap of {} s, {} things, at most {} points a cloud",
                       static_cast<double>(scene_.route().lapNs()) * 1e-9, scene_.things().size(), lidar_.maxPoints());
    }
    const int64_t elapsed_ns = (time.now - *start_).nanos();
    const Motion  ego = scene_.ego(elapsed_ns);
    this->sendNavigation(time, elapsed_ns, ego);

    // The number of the cloud nearest to this step: a new number is a new cloud. After a late step there is one cloud and not all that were due.
    const int64_t shifted = elapsed_ns + step_ns_ / 2;
    const int64_t number = shifted / cloud_ns_ - (shifted % cloud_ns_ < 0 ? 1 : 0);
    if (number != last_cloud_) {
        last_cloud_ = number;
        this->sendCloud(time, elapsed_ns);
    }
    return hypha::ready();
}

void SoakSimulator::sendStatic(const hypha::CycleTime& time)
{
    geometry_msgs::TransformStamped antenna;
    antenna.header.stamp = time.stamp;
    antenna.header.frame_id = base_frame_;
    antenna.child_frame_id = gnss_frame_;
    antenna.transform.translation.x = antenna_[0];
    antenna.transform.translation.y = antenna_[1];
    antenna.transform.translation.z = antenna_[2];
    antenna.transform.rotation = quaternion(0.0);
    tf2_msgs::TFMessage message;
    message.transforms.push_back(antenna);
    tf_static.send(message);
}

void SoakSimulator::sendNavigation(const hypha::CycleTime& time, int64_t elapsed_ns, const Motion& ego)
{
    const double cosine = std::cos(ego.heading);
    const double sine = std::sin(ego.heading);

    // The orientation goes before the fix: the poser takes the newest one when a fix arrives.
    {
        const Noise                                     noise(seed_, Stream::ORIENTATION, elapsed_ns);
        autoware_sensing_msgs::GnssInsOrientationStamped message;
        message.header.stamp = time.stamp;
        message.header.frame_id = gnss_frame_;
        message.orientation.orientation = measured(ego.heading, noise, 0, deviations_.orientation);
        message.orientation.rmse_rotation_x = static_cast<float>(deviations_.orientation);
        message.orientation.rmse_rotation_y = static_cast<float>(deviations_.orientation);
        message.orientation.rmse_rotation_z = static_cast<float>(deviations_.orientation);
        autoware_orientation.send(message);
    }
    {
        const Noise            noise(seed_, Stream::FIX, elapsed_ns);
        const double           x = ego.x + cosine * antenna_[0] - sine * antenna_[1] + deviations_.position * noise.normal(0);
        const double           y = ego.y + sine * antenna_[0] + cosine * antenna_[1] + deviations_.position * noise.normal(1);
        const double           z = antenna_[2] + deviations_.position * noise.normal(2);
        sensor_msgs::NavSatFix message;
        message.header.stamp = time.stamp;
        message.header.frame_id = gnss_frame_;
        message.status.status = sensor_msgs::NavSatStatus::STATUS_FIX;
        message.status.service = sensor_msgs::NavSatStatus::SERVICE_GPS;
        // The poser takes z as the altitude above the one of the origin and not from the projection, whose plane leaves the round earth (1 mm
        // at 100 m): so the altitude here is that too.
        double projected = 0.0;
        projection_.Reverse(x, y, z, message.latitude, message.longitude, projected);
        message.altitude = projection_.HeightOrigin() + z;
        setDiagonal(message.position_covariance, deviations_.position);
        message.position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        fix.send(message);
    }
    {
        const Noise                               noise(seed_, Stream::TWIST, elapsed_ns);
        geometry_msgs::TwistWithCovarianceStamped message;
        message.header.stamp = time.stamp;
        message.header.frame_id = base_frame_;
        message.twist.twist.linear.x = ego.speed + deviations_.speed * noise.normal(0);
        message.twist.twist.angular.z = ego.yaw_rate + deviations_.turn * noise.normal(1);
        message.twist.covariance[0] = deviations_.speed * deviations_.speed;
        for (const size_t axis : {1U, 2U, 3U, 4U}) {
            message.twist.covariance[axis * 7] = kUnobserved;
        }
        message.twist.covariance[35] = deviations_.turn * deviations_.turn;
        twist.send(message);
    }
    {
        const Noise      noise(seed_, Stream::IMU, elapsed_ns);
        const double     turn = deviations_.imu_angular_velocity;
        const double     push = deviations_.imu_linear_acceleration;
        sensor_msgs::Imu message;
        message.header.stamp = time.stamp;
        message.header.frame_id = base_frame_;
        message.orientation = measured(ego.heading, noise, 0, deviations_.imu_orientation);
        message.angular_velocity.x = turn * noise.normal(3);
        message.angular_velocity.y = turn * noise.normal(4);
        message.angular_velocity.z = ego.yaw_rate + turn * noise.normal(5);
        message.linear_acceleration.x = ego.acceleration + push * noise.normal(6);
        message.linear_acceleration.y = ego.speed * ego.yaw_rate + push * noise.normal(7);
        message.linear_acceleration.z = kGravity + push * noise.normal(8);
        setDiagonal(message.orientation_covariance, deviations_.imu_orientation);
        setDiagonal(message.angular_velocity_covariance, deviations_.imu_angular_velocity);
        setDiagonal(message.linear_acceleration_covariance, deviations_.imu_linear_acceleration);
        imu.send(message);
    }
    {
        nav_msgs::Odometry message;
        message.header.stamp = time.stamp;
        message.header.frame_id = map_frame_;
        message.child_frame_id = base_frame_;
        message.pose.pose.position.x = ego.x;
        message.pose.pose.position.y = ego.y;
        message.pose.pose.orientation = quaternion(ego.heading);
        message.twist.twist.linear.x = ego.speed;
        message.twist.twist.angular.z = ego.yaw_rate;
        truth_odometry.send(message);
    }
}

void SoakSimulator::sendCloud(const hypha::CycleTime& time, int64_t elapsed_ns)
{
    // what the lidar saw then
    const hypha_msgs::RosTime stamp = hypha::toRosTime(time.now - cloud_delay_);
    const int64_t             seen_ns = elapsed_ns - cloud_delay_.nanos();
    scene_.boxes(seen_ns, boxes_);
    hits_.resize(boxes_.size());

    // The points are written in place, into a loan of the output (memory of its own when no slot is free).
    const Noise noise(seed_, Stream::LIDAR, seen_ns);
    cloud_head_.header.stamp = stamp;
    static_cast<void>(cloud.sendInPlace(cloud_head_, lidar_.maxPoints() * sizeof(LidarPoint), [&](hypha::Loan<sensor_msgs::PointCloud2>& loan) {
        const size_t points = lidar_.cast(boxes_, noise, loan.data(), hits_);
        loan.message().width = static_cast<uint32_t>(points);
        loan.message().row_step = static_cast<uint32_t>(points * sizeof(LidarPoint));
        return points * sizeof(LidarPoint);
    }));

    using Classification = autoware_perception_msgs::ObjectClassification;
    autoware_perception_msgs::TrackedObjects objects;
    objects.header.stamp = stamp;
    objects.header.frame_id = map_frame_;
    for (size_t i = 0; i < scene_.things().size(); ++i) {
        if (hits_[i] < visible_points_) {
            continue;
        }
        const Thing&                            thing = scene_.things()[i];
        const Motion                            motion = scene_.motion(i, seen_ns);
        autoware_perception_msgs::TrackedObject object;
        object.object_id = idOf(seed_, i);
        object.existence_probability = 1.0F;
        object.classification.resize(1);
        object.classification[0].label = thing.vehicle ? Classification::CAR : Classification::UNKNOWN;
        object.classification[0].probability = 1.0F;
        auto& kinematics = object.kinematics;
        kinematics.pose_with_covariance.pose.position.x = motion.x;
        kinematics.pose_with_covariance.pose.position.y = motion.y;
        kinematics.pose_with_covariance.pose.position.z = thing.height / 2.0;  // the centre, as the shape estimation has it
        kinematics.pose_with_covariance.pose.orientation = quaternion(motion.heading);
        kinematics.twist_with_covariance.twist.linear.x = motion.speed;
        kinematics.twist_with_covariance.twist.angular.z = motion.yaw_rate;
        kinematics.acceleration_with_covariance.accel.linear.x = motion.acceleration;
        kinematics.orientation_availability = autoware_perception_msgs::TrackedObjectKinematics::AVAILABLE;
        kinematics.is_stationary = thing.lane.laps == 0 ? 1 : 0;
        object.shape.type = autoware_perception_msgs::Shape::BOUNDING_BOX;
        object.shape.dimensions.x = thing.length;
        object.shape.dimensions.y = thing.width;
        object.shape.dimensions.z = thing.height;
        objects.objects.push_back(object);
    }
    truth_objects.send(objects);
}

}  // namespace soak_simulator
