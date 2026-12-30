#include "soak_simulator/soak_simulator.h"

#include <cmath>
#include <utility>

HYPHA_LOG_MODULE_INIT("soak_simulator")

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

constexpr double kGravity = 9.80665;  // [m/s^2]

/// The variance of what the sensor does not observe, as the Applanix client sends it.
constexpr double kUnobserved = 10000.0;

GeographicLib::LocalCartesian readProjection()
{
    const hypha::ConfigView table = config("map_origin");
    return GeographicLib::LocalCartesian(table.required<double>("latitude", constraints::range(-90.0, 90.0)),
                                         table.required<double>("longitude", constraints::range(-180.0, 180.0)),
                                         table.required<double>("altitude", constraints::range(-1e4, 1e4)));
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

/// The three equal variances of a 3 x 3 covariance.
template <typename Covariance>
void setDiagonal(Covariance& covariance, double stddev)
{
    covariance[0] = covariance[4] = covariance[8] = stddev * stddev;
}

}  // namespace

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
    : world_(readWorld()),
      gnss_frame_(config("gnss").required<std::string>("frame", constraints::nonempty())),
      step_ns_(periodOf(config(), "rate_hz")),
      deviations_(readDeviations()),
      antenna_(config("gnss").required<std::array<double, 3>>("position", constraints::range(-100.0, 100.0))),
      projection_(readProjection())
{
}

void SoakSimulator::setup(hypha::Node&)
{
    this->setRate(hypha::Hz(1e9 / static_cast<double>(step_ns_)));
}

hypha::State SoakSimulator::step(const hypha::CycleTime& time)
{
    if (!announced_) {
        announced_ = true;
        tf2_msgs::TFMessage message;
        message.transforms.push_back(mountOf(world_.base_frame, gnss_frame_, antenna_, attitudeOf(0.0)));
        message.transforms[0].header.stamp = time.stamp;
        tf_static.send(message);
        HYPHA_LOG_INFO("the drive starts: a lap of {} s, {} things", static_cast<double>(world_.scene.route().lapNs()) * 1e-9, world_.scene.things().size());
    }
    const int64_t                   now_ns = worldTime(time);
    const Motion                    ego = world_.scene.ego(now_ns);
    const Attitude                  attitude = world_.scene.terrain().attitude(ego);
    const geometry_msgs::Quaternion orientation = attitudeOf(ego.heading, attitude.pitch, attitude.roll);
    const double                    speed = ego.speed / std::cos(attitude.pitch);  // along the slope, not over the map
    const double                    turn = ego.yaw_rate;

    // The orientation goes before the fix: the poser takes the newest one when a fix arrives.
    {
        const Noise                                     noise(world_.seed, Stream::ORIENTATION, now_ns);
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
        const Noise            noise(world_.seed, Stream::FIX, now_ns);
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
        const Noise                               noise(world_.seed, Stream::TWIST, now_ns);
        geometry_msgs::TwistWithCovarianceStamped message;
        message.header.stamp = time.stamp;
        message.header.frame_id = world_.base_frame;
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
        const Noise      noise(world_.seed, Stream::IMU, now_ns);
        const double     turning = deviations_.imu_angular_velocity;
        const double     push = deviations_.imu_linear_acceleration;
        const auto       up = turned(quaternion(-orientation.x, -orientation.y, -orientation.z, orientation.w), {0.0, 0.0, kGravity});
        sensor_msgs::Imu message;
        message.header.stamp = time.stamp;
        message.header.frame_id = world_.base_frame;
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
        message.header.frame_id = world_.map_frame;
        message.child_frame_id = world_.base_frame;
        message.pose.pose.position.x = ego.x;
        message.pose.pose.position.y = ego.y;
        message.pose.pose.position.z = attitude.z;
        message.pose.pose.orientation = orientation;
        message.twist.twist.linear.x = speed;
        message.twist.twist.angular.z = turn;
        truth_odometry.send(message);
    }
    return hypha::ready();
}

}  // namespace soak_simulator
