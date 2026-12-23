#include "soak_simulator/soak_simulator.h"

#include "soak_simulator/city.h"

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

Kind kindOf(const std::string& name)
{
    for (const auto& [kind, text] : {std::pair{Kind::CAR, "car"}, {Kind::TRUCK, "truck"}, {Kind::BUS, "bus"}, {Kind::BICYCLE, "bicycle"}}) {
        if (name == text) {
            return kind;
        }
    }
    throw std::invalid_argument("a vehicle is a car, a truck, a bus or a bicycle, not a " + name);
}

/// The city that the table [city] asks for, or nothing when the file has none.
std::optional<City::Parameters> readCity()
{
    const hypha::ConfigView  table = config("city");
    const std::optional<int> period = table.optional<int>("period_laps", constraints::range(1, 100));
    if (!period.has_value()) {
        return std::nullopt;
    }
    const auto       count = constraints::range(0, 1000);
    City::Parameters p{};
    p.ground.hill_height = table.required<double>("hill_height", constraints::range(0.0, 20.0));
    p.ground.hill_length = table.required<double>("hill_length", constraints::range(10.0, 10000.0));
    p.ground.kerb = table.required<double>("kerb", constraints::range(0.0, 0.5));
    p.range = config("lidar").required<double>("range_max");
    p.period_laps = *period;
    p.parked = table.required<double>("parked", constraints::range(0.0, 1.0));
    p.pedestrians = table.required<uint32_t>("pedestrians", count);
    p.crossing_people = table.required<uint32_t>("crossing_people", constraints::range(0, 4));
    p.cyclists = table.required<uint32_t>("cyclists", count);
    p.cross_traffic = table.required<uint32_t>("cross_traffic", count);
    return p;
}

uint32_t readSeed()
{
    return config().required<uint32_t>("seed");
}

Scene readScene()
{
    std::vector<Thing> things;
    const auto         read = [&things](const hypha::ConfigView& entry, const Lane& lane, Kind kind) {
        things.push_back({lane, entry.required<double>("length"), entry.required<double>("width"), entry.required<double>("height"), kind});
    };
    for (const hypha::ConfigView& entry : config().list("vehicles")) {
        read(entry,
             {entry.required<double>("offset"), entry.required<int>("laps", constraints::range(-10, 10)),
              entry.required<double>("phase", constraints::range(0.0, 1.0))},
             kindOf(entry.optional<std::string>("kind", "car")));
    }
    for (const hypha::ConfigView& entry : config().list("fixtures")) {
        read(entry, {entry.required<double>("offset"), 0, entry.required<double>("phase", constraints::range(0.0, 1.0))}, Kind::FIXTURE);
    }
    Route route = readRoute();
    if (const std::optional<City::Parameters> parameters = readCity()) {
        City city(route, *parameters, std::move(things), readSeed());
        if (city.left_out > 0) {
            HYPHA_LOG_WARN("{} who would cross the road found no time at which it is free: they are left out", city.left_out);
        }
        return Scene(std::move(route), std::move(city.things), std::move(city.terrain));
    }
    return Scene(std::move(route), std::move(things));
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

geometry_msgs::Quaternion product(const geometry_msgs::Quaternion& a, const geometry_msgs::Quaternion& b)
{
    geometry_msgs::Quaternion q;
    q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    return q;
}

geometry_msgs::Quaternion quaternion(double x, double y, double z, double w)
{
    geometry_msgs::Quaternion q;
    q.x = x;
    q.y = y;
    q.z = z;
    q.w = w;
    return q;
}

/// First the roll about x, then the pitch about y, then the yaw about z.
geometry_msgs::Quaternion quaternion(double yaw, double pitch = 0.0, double roll = 0.0)
{
    return product(product(quaternion(0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0)), quaternion(0.0, std::sin(pitch / 2.0), 0.0, std::cos(pitch / 2.0))),
                   quaternion(std::sin(roll / 2.0), 0.0, 0.0, std::cos(roll / 2.0)));
}

/// @p vector of the axes that @p q turns, in the axes it turns them from.
std::array<double, 3> turned(const geometry_msgs::Quaternion& q, const std::array<double, 3>& vector)
{
    const auto r = product(product(q, quaternion(vector[0], vector[1], vector[2], 0.0)), quaternion(-q.x, -q.y, -q.z, q.w));
    return {r.x, r.y, r.z};
}

/// The attitude @p q of a vehicle as a sensor measures it: with small rotations about the three axes of the vehicle, numbers @p first to
/// @p first + 2 of @p noise.
geometry_msgs::Quaternion measured(const geometry_msgs::Quaternion& q, const Noise& noise, uint64_t first, double stddev)
{
    const double x = stddev * noise.normal(first) / 2.0;
    const double y = stddev * noise.normal(first + 1) / 2.0;
    const double z = stddev * noise.normal(first + 2) / 2.0;
    const double scale = 1.0 / std::sqrt(1.0 + x * x + y * y + z * z);
    return product(q, quaternion(x * scale, y * scale, z * scale, scale));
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

uint64_t SoakSimulator::cloudBound() const
{
    return hypha::serializedSize(cloudHead(), lidar_.maxPoints() * sizeof(LidarPoint));
}

uint64_t SoakSimulator::objectsBound() const
{
    // every thing in one message, each with one classification and no footprint
    autoware_perception_msgs::TrackedObject object;
    object.classification.resize(1);
    autoware_perception_msgs::TrackedObjects all;
    all.header.frame_id = readFrame("map");
    all.objects.assign(scene_.things().size(), object);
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
    : scene_(checked(readScene)),
      lidar_(checked(readLidar)),
      map_frame_(readFrame("map")),
      base_frame_(readFrame("base")),
      gnss_frame_(readFrame("gnss")),
      step_ns_(periodOf("navigation_hz")),
      cloud_ns_(periodOf("lidar_hz")),
      cloud_delay_(hypha::Duration::fromNanos(int64_t{config("lidar").required<uint32_t>("delay_ms", constraints::range(0, 10000))} * 1'000'000)),
      seed_(readSeed()),
      deviations_(readDeviations()),
      antenna_(config("gnss").required<std::array<double, 3>>("position", constraints::range(-100.0, 100.0))),
      projection_(readProjection()),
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

void SoakSimulator::step(const hypha::CycleTime& time)
{
    if (!start_.has_value()) {
        start_ = time.now;
        this->sendStatic(time);
        HYPHA_LOG_INFO("the drive starts: a lap of {} s, {} things, at most {} points a cloud",
                       static_cast<double>(scene_.route().lapNs()) * 1e-9, scene_.things().size(), lidar_.maxPoints());
    }
    const int64_t elapsed_ns = (time.now - *start_).nanos();
    this->sendNavigation(time, elapsed_ns);

    // The number of the cloud nearest to this step: a new number is a new cloud. After a late step there is one cloud and not all that were due.
    const int64_t shifted = elapsed_ns + step_ns_ / 2;
    const int64_t number = shifted / cloud_ns_ - (shifted % cloud_ns_ < 0 ? 1 : 0);
    if (number != last_cloud_) {
        last_cloud_ = number;
        this->sendCloud(time, elapsed_ns);
    }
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

void SoakSimulator::sendNavigation(const hypha::CycleTime& time, int64_t elapsed_ns)
{
    const Motion                    ego = scene_.ego(elapsed_ns);
    const Attitude                  attitude = scene_.terrain().attitude(ego);
    const geometry_msgs::Quaternion orientation = quaternion(ego.heading, attitude.pitch, attitude.roll);
    const double                    speed = ego.speed / std::cos(attitude.pitch);  // along the slope, not over the map
    const double                    turn = ego.yaw_rate;

    // The orientation goes before the fix: the poser takes the newest one when a fix arrives.
    {
        const Noise                                     noise(seed_, Stream::ORIENTATION, elapsed_ns);
        autoware_sensing_msgs::GnssInsOrientationStamped message;
        message.header.stamp = time.stamp;
        message.header.frame_id = gnss_frame_;
        message.orientation.orientation = measured(orientation, noise, 0, deviations_.orientation);
        message.orientation.rmse_rotation_x = static_cast<float>(deviations_.orientation);
        message.orientation.rmse_rotation_y = static_cast<float>(deviations_.orientation);
        message.orientation.rmse_rotation_z = static_cast<float>(deviations_.orientation);
        autoware_orientation.send(message);
    }
    {
        const Noise            noise(seed_, Stream::FIX, elapsed_ns);
        const auto             antenna = turned(orientation, antenna_);
        const double           x = ego.x + antenna[0] + deviations_.position * noise.normal(0);
        const double           y = ego.y + antenna[1] + deviations_.position * noise.normal(1);
        const double           z = attitude.z + antenna[2] + deviations_.position * noise.normal(2);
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
        message.twist.twist.linear.x = speed + deviations_.speed * noise.normal(0);
        message.twist.twist.angular.z = turn + deviations_.turn * noise.normal(1);
        message.twist.covariance[0] = deviations_.speed * deviations_.speed;
        for (const size_t axis : {1U, 2U, 3U, 4U}) {
            message.twist.covariance[axis * 7] = kUnobserved;
        }
        message.twist.covariance[35] = deviations_.turn * deviations_.turn;
        twist.send(message);
    }
    {
        // What it feels of the weight is on its x and y too when the vehicle stands on a slope. The turning about x and y as the slope changes is
        // left out: it is below 0.05 rad/s, and the stack takes the turning about z alone.
        const Noise      noise(seed_, Stream::IMU, elapsed_ns);
        const double     turning = deviations_.imu_angular_velocity;
        const double     push = deviations_.imu_linear_acceleration;
        const auto       up = turned(quaternion(-orientation.x, -orientation.y, -orientation.z, orientation.w), {0.0, 0.0, kGravity});
        sensor_msgs::Imu message;
        message.header.stamp = time.stamp;
        message.header.frame_id = base_frame_;
        message.orientation = measured(orientation, noise, 0, deviations_.imu_orientation);
        message.angular_velocity.x = turning * noise.normal(3);
        message.angular_velocity.y = turning * noise.normal(4);
        message.angular_velocity.z = turn + turning * noise.normal(5);
        message.linear_acceleration.x = up[0] + ego.acceleration + push * noise.normal(6);
        message.linear_acceleration.y = up[1] + ego.speed * ego.yaw_rate + push * noise.normal(7);
        message.linear_acceleration.z = up[2] + push * noise.normal(8);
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
        message.pose.pose.position.z = attitude.z;
        message.pose.pose.orientation = orientation;
        message.twist.twist.linear.x = speed;
        message.twist.twist.angular.z = turn;
        truth_odometry.send(message);
    }
}

void SoakSimulator::sendCloud(const hypha::CycleTime& time, int64_t elapsed_ns)
{
    // what the lidar saw then
    const hypha_msgs::RosTime stamp = hypha::toRosTime(time.now - cloud_delay_);
    const int64_t             seen_ns = elapsed_ns - cloud_delay_.nanos();
    const GroundView          ground(scene_.terrain(), scene_.ego(seen_ns));
    scene_.boxes(seen_ns, boxes_, owners_);
    hits_.resize(boxes_.size());

    // The points are written in place, into a loan of the output (memory of its own when no slot is free).
    const Noise noise(seed_, Stream::LIDAR, seen_ns);
    cloud_head_.header.stamp = stamp;
    static_cast<void>(cloud.sendInPlace(cloud_head_, lidar_.maxPoints() * sizeof(LidarPoint), [&](hypha::Loan<sensor_msgs::PointCloud2>& loan) {
        const size_t points = lidar_.cast(ground, boxes_, noise, loan.data(), hits_);
        loan.message().width = static_cast<uint32_t>(points);
        loan.message().row_step = static_cast<uint32_t>(points * sizeof(LidarPoint));
        return points * sizeof(LidarPoint);
    }));

    thing_hits_.assign(scene_.things().size(), 0);
    for (size_t i = 0; i < boxes_.size(); ++i) {
        thing_hits_[owners_[i]] += hits_[i];
    }
    autoware_perception_msgs::TrackedObjects objects;
    objects.header.stamp = stamp;
    objects.header.frame_id = map_frame_;
    for (size_t i = 0; i < scene_.things().size(); ++i) {
        const std::optional<Motion> at = scene_.motion(i, seen_ns);
        if (!at.has_value() || thing_hits_[i] < visible_points_) {
            continue;
        }
        const Thing&                            thing = scene_.things()[i];
        const Motion&                           motion = *at;
        autoware_perception_msgs::TrackedObject object;
        object.object_id = idOf(seed_, i);
        object.existence_probability = 1.0F;
        object.classification.resize(1);
        object.classification[0].label = labelOf(thing.kind);
        object.classification[0].probability = 1.0F;
        auto& kinematics = object.kinematics;
        kinematics.pose_with_covariance.pose.position.x = motion.x;
        kinematics.pose_with_covariance.pose.position.y = motion.y;
        kinematics.pose_with_covariance.pose.position.z = scene_.terrain().height(motion.x, motion.y) + thing.height / 2.0;  // the centre
        kinematics.pose_with_covariance.pose.orientation = quaternion(motion.heading);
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
}

}  // namespace soak_simulator
