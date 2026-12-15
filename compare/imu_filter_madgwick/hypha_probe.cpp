// The Hypha probe of the comparison. Its twin for ROS 1 is ros_probe.py: keep the two in step.
//
//   hypha_probe <input.csv> <output.csv> <rate_hz> <started_file>
//
// Replays input.csv at rate_hz: for each row it publishes the magnetometer message, then the
// IMU message with the same stamp, and notes the monotonic time just before the IMU publish
// call (t_sent_ns). It records the monotonic time on entering the callback of the /imu/data
// message and of the /tf message with the same stamp (t_received_ns, tf_t_received_ns). The
// output file has one row per input row; a column of an output that never came is empty.
// started_file is created when the replay begins.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/MagneticField.h>
#include <tf2_msgs/TFMessage.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr const char*  FRAME_ID = "imu_link";
constexpr auto         READY_TIMEOUT = std::chrono::seconds(60);
constexpr auto         SETTLE = std::chrono::seconds(1);
constexpr auto         DRAIN = std::chrono::seconds(3);
constexpr auto         TURN = hypha::Duration::fromMillis(10);
constexpr std::int64_t NANOS = 1'000'000'000;

std::int64_t monotonicNanos()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()
    )
        .count();
}

struct Sample
{
    std::int64_t          stamp;
    std::array<double, 9> values;  // gyro, accelerometer, magnetometer
};

// One input row and what came back for it. Empty optionals print as empty columns.
struct Row
{
    std::int64_t                stamp{};
    std::optional<std::int64_t> sent;
    std::optional<std::int64_t> received;
    std::string                 imuColumns;  // orientation to linear acceleration, frame_id
    std::optional<std::int64_t> tfReceived;
    std::string                 tfColumns;  // rotation, frames
};

hypha_msgs::RosTime rosTime(std::int64_t stamp)
{
    return {static_cast<std::uint32_t>(stamp / NANOS), static_cast<std::uint32_t>(stamp % NANOS)};
}

std::int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<std::int64_t>(stamp.secs) * NANOS + stamp.nsecs;
}

std::vector<Sample> readInput(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::vector<Sample> samples;
    std::string         line;
    std::getline(file, line);  // the header
    while (std::getline(file, line)) {
        std::istringstream fields(line);
        std::string        field;
        std::getline(fields, field, ',');
        Sample sample{std::stoll(field), {}};
        for (double& value : sample.values) {
            std::getline(fields, field, ',');
            value = std::stod(field);
        }
        samples.push_back(sample);
    }
    return samples;
}

sensor_msgs::Imu imuMessage(const Sample& sample)
{
    sensor_msgs::Imu message;
    message.header.stamp = rosTime(sample.stamp);
    message.header.frame_id = FRAME_ID;
    message.angular_velocity.x = sample.values[0];
    message.angular_velocity.y = sample.values[1];
    message.angular_velocity.z = sample.values[2];
    message.linear_acceleration.x = sample.values[3];
    message.linear_acceleration.y = sample.values[4];
    message.linear_acceleration.z = sample.values[5];
    return message;
}

sensor_msgs::MagneticField magMessage(const Sample& sample)
{
    sensor_msgs::MagneticField message;
    message.header.stamp = rosTime(sample.stamp);
    message.header.frame_id = FRAME_ID;
    message.magnetic_field.x = sample.values[6];
    message.magnetic_field.y = sample.values[7];
    message.magnetic_field.z = sample.values[8];
    return message;
}

std::string joined(const std::vector<double>& values)
{
    std::string text;
    for (const double value : values) {
        text += std::format("{},", value);
    }
    return text;
}

std::string imuColumns(const sensor_msgs::Imu& m)
{
    std::vector<double> values{m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w};
    values.insert(values.end(), m.orientation_covariance.begin(), m.orientation_covariance.end());
    values.insert(
        values.end(),
        {m.angular_velocity.x,
         m.angular_velocity.y,
         m.angular_velocity.z,
         m.linear_acceleration.x,
         m.linear_acceleration.y,
         m.linear_acceleration.z}
    );
    return joined(values) + m.header.frame_id;
}

std::string tfColumns(const geometry_msgs::TransformStamped& t)
{
    const auto& q = t.transform.rotation;
    return joined({q.x, q.y, q.z, q.w}) + t.header.frame_id + ">" + t.child_frame_id;
}

template <typename T>
std::string column(const std::optional<T>& value)
{
    return value ? std::format("{}", *value) : "";
}

void writeRows(const std::string& path, const std::vector<Row>& rows)
{
    std::ofstream file(path);
    file << "stamp_ns,t_sent_ns,t_received_ns";
    for (const char* name : {"orientation_x", "orientation_y", "orientation_z", "orientation_w"}) {
        file << ',' << name;
    }
    for (int i = 0; i < 9; ++i) {
        file << ",orientation_covariance_" << i;
    }
    file << ",angular_velocity_x,angular_velocity_y,angular_velocity_z"
         << ",linear_acceleration_x,linear_acceleration_y,linear_acceleration_z,frame_id"
         << ",tf_t_received_ns,tf_rotation_x,tf_rotation_y,tf_rotation_z,tf_rotation_w,tf_frames\n";
    const std::string noImu(19, ',');  // 20 empty columns
    const std::string noTf(4, ',');  // 5 empty columns
    for (const Row& row : rows) {
        file << row.stamp << ',' << column(row.sent) << ',' << column(row.received) << ','
             << (row.received ? row.imuColumns : noImu) << ',' << column(row.tfReceived) << ','
             << (row.tfReceived ? row.tfColumns : noTf) << '\n';
    }
}

// Runs the node's callbacks until done() or the timeout. True when done() came first.
template <typename Done>
bool runUntil(hypha::testing::Bus& node, Done done, std::chrono::steady_clock::duration timeout)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        (void)node.runFor(TURN);
    }
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 5) {
        std::fprintf(
            stderr, "usage: hypha_probe <input.csv> <output.csv> <rate_hz> <started_file>\n"
        );
        return 2;
    }
    try {
        const std::vector<Sample> samples = readInput(argv[1]);
        const std::int64_t        periodNanos = std::llround(1e9 / std::stod(argv[3]));
        std::vector<Row>          rows;
        std::unordered_map<std::int64_t, std::size_t> rowOfStamp;
        for (const Sample& sample : samples) {
            rowOfStamp[sample.stamp] = rows.size();
            rows.emplace_back().stamp = sample.stamp;
        }
        std::size_t received = 0;

        hypha::testing::Bus node("compare_probe");
        auto        imuPub = node.advertise<sensor_msgs::Imu>(hypha::Topic{"/imu/data_raw"});
        auto        magPub = node.advertise<sensor_msgs::MagneticField>(hypha::Topic{"/imu/mag"});
        auto        imuSub = node.subscribe<sensor_msgs::Imu>(
            hypha::Topic{"/imu/data"}, [&](const hypha::testing::MessagePtr<sensor_msgs::Imu>& message) {
                const std::int64_t now = monotonicNanos();
                Row&               row = rows[rowOfStamp.at(stampNanos(message->header.stamp))];
                if (!row.received) {
                    row.received = now;
                    row.imuColumns = imuColumns(*message);
                    ++received;
                }
            }
        );
        auto tfSub = node.subscribe<tf2_msgs::TFMessage>(
            hypha::Topic{"/tf"}, [&](const hypha::testing::MessagePtr<tf2_msgs::TFMessage>& message) {
                const std::int64_t                     now = monotonicNanos();
                const geometry_msgs::TransformStamped& t = message->transforms.at(0);
                Row& row = rows[rowOfStamp.at(stampNanos(t.header.stamp))];
                if (!row.tfReceived) {
                    row.tfReceived = now;
                    row.tfColumns = tfColumns(t);
                }
            }
        );

        const auto subscribed = [&] {
            return imuPub.subscriberCount().value_or(0) > 0
                && magPub.subscriberCount().value_or(0) > 0;
        };
        if (!runUntil(node, subscribed, READY_TIMEOUT)) {
            throw std::runtime_error("the node did not subscribe in time");
        }
        runUntil(
            node,
            [] {
                return false;
            },
            SETTLE
        );

        std::size_t        next = 0;
        const std::int64_t start =
            monotonicNanos() + periodNanos;  // the timer's first call is due then
        const hypha::testing::Timer timer = node.timer(hypha::Duration::fromNanos(periodNanos), [&] {
            while (next < samples.size()
                   && start + static_cast<std::int64_t>(next) * periodNanos <= monotonicNanos()) {
                const sensor_msgs::Imu           imu = imuMessage(samples[next]);
                const sensor_msgs::MagneticField mag = magMessage(samples[next]);
                (void)magPub.publish(mag);
                rows[next].sent = monotonicNanos();
                (void)imuPub.publish(imu);
                ++next;
            }
        });
        std::ofstream(argv[4]).close();
        const auto sendingLimit =
            std::chrono::nanoseconds(samples.size() * periodNanos) + READY_TIMEOUT;
        runUntil(
            node,
            [&] {
                return next == samples.size();
            },
            sendingLimit
        );
        runUntil(
            node,
            [&] {
                return received == samples.size();
            },
            DRAIN
        );
        writeRows(argv[2], rows);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "hypha_probe: %s\n", error.what());
        return 1;
    }
}
