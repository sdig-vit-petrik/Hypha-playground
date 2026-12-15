// The tests of the driver node on a bus, against the simulated HAP of lidar_simulator.cpp. The
// upstream driver has no tests of its own, so these are new. Each case runs the simulator and the
// node as processes of their own, on UDP ports of this host as the SDK and a lidar use them (the
// lidar at 127.0.0.1, which macOS's loopback has as Linux's does, this host at the address of its
// first network interface, which must be up), and the test joins the
// bus as a node and receives what the node publishes. The domain is that of the test
// (hypha_add_test).
//
// The simulator sends packets of 96 points whose stamps run at 452 kHz, and the node frames them
// by those stamps (a synchronised lidar); the wall pace of the packets is 1 ms, five times slower
// than the lidar, so that a busy host does not overflow the socket of the SDK. A frame is then
// 471 or so packets, 2.1 frames a second.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <hypha_msgs/NodeState.h>

#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include "stream_formulas.h"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <signal.h>
#include <spawn.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

extern char** environ;

namespace {

using namespace livox_hap::stream;
using livox_ros_driver2::CustomMsg;
using sensor_msgs::Imu;
using sensor_msgs::PointCloud2;

constexpr uint32_t kPointStep = 26;
constexpr uint64_t kPackets = 3000;  // 6 frames: 3 s of the lidar at a pace of 1 ms
constexpr int64_t  kSlowPaceNs = 1'000'000;
constexpr int64_t  kPointNs = 2212;  // 2124 x 0.1 us over 96 points, as the SDK's callback divides them

// This host's address on its first network interface: where the lidar sends to. The SDK binds it,
// and a lidar at another address of the same host reaches it.
std::string hostAddress()
{
    std::string address = "127.0.0.1";
    ifaddrs*    interfaces = nullptr;
    if (getifaddrs(&interfaces) != 0) {
        return address;
    }
    for (const ifaddrs* entry = interfaces; entry != nullptr; entry = entry->ifa_next) {
        const bool isIpv4 = entry->ifa_addr != nullptr && entry->ifa_addr->sa_family == AF_INET;
        if (isIpv4 && (entry->ifa_flags & IFF_LOOPBACK) == 0 && (entry->ifa_flags & IFF_UP) != 0) {
            char text[INET_ADDRSTRLEN] = {};
            inet_ntop(AF_INET, &reinterpret_cast<const sockaddr_in*>(entry->ifa_addr)->sin_addr, text, sizeof(text));
            address = text;
            break;
        }
    }
    freeifaddrs(interfaces);
    return address;
}

std::string readFile(const std::string& path)
{
    std::ifstream       file(path, std::ios::binary);
    std::stringstream contents;
    contents << file.rdbuf();
    return contents.str();
}

/// @p text with the line @p from, which it must hold, replaced by @p to.
std::string replaced(std::string text, const std::string& from, const std::string& to)
{
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    if (at != std::string::npos) {
        text.replace(at, from.size(), to);
    }
    return text;
}

/// A program as a process, with its output in a file. stop() ends it with SIGTERM, as a supervisor does.
class Process
{
  public:
    Process(const std::string& program, const std::vector<std::string>& arguments, const std::string& output)
    {
        posix_spawn_file_actions_t files;
        posix_spawn_file_actions_init(&files);
        posix_spawn_file_actions_addopen(&files, 1, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&files, 1, 2);
        // The process gets the default dispositions, whatever the test inherited.
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        sigset_t terminating;
        sigemptyset(&terminating);
        sigaddset(&terminating, SIGINT);
        sigaddset(&terminating, SIGTERM);
        posix_spawnattr_setsigdefault(&attributes, &terminating);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);
        std::vector<char*> argv = {const_cast<char*>(program.c_str())};
        for (const std::string& argument : arguments) {
            argv.push_back(const_cast<char*>(argument.c_str()));
        }
        argv.push_back(nullptr);
        this->running = posix_spawn(&this->pid, program.c_str(), &files, &attributes, argv.data(), environ) == 0;
        posix_spawnattr_destroy(&attributes);
        posix_spawn_file_actions_destroy(&files);
    }

    ~Process()
    {
        this->stop();
    }

    /// @return True while the process runs. Once it has ended, its exit status is in exitCode.
    bool alive()
    {
        if (!this->running) {
            return false;
        }
        int status = 0;
        if (waitpid(this->pid, &status, WNOHANG) == this->pid) {
            this->running = false;
            this->exitCode = WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
        }
        return this->running;
    }

    void terminate()
    {
        kill(this->pid, SIGTERM);
    }

    /// Ends the process as a supervisor does, and waits up to 10 s; @return how long it took.
    double stop()
    {
        const auto begun = std::chrono::steady_clock::now();
        if (this->alive()) {
            this->terminate();
            for (int waited = 0; waited < 200 && this->alive(); ++waited) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
        if (this->running) {
            kill(this->pid, SIGKILL);
            waitpid(this->pid, nullptr, 0);
            this->running = false;
        }
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
    }

    int exitCode = -1;

  private:
    pid_t pid = 0;
    bool  running = false;
};

/// What the test received from the node, in arrival order.
struct Received
{
    void onCloud(const hypha::testing::MessagePtr<PointCloud2>& cloud)
    {
        this->clouds.push_back(*cloud);
        this->cloudTimes.push_back(std::chrono::system_clock::now());
    }

    void onCustom(const hypha::testing::MessagePtr<CustomMsg>& message)
    {
        this->customs.push_back(*message);
    }

    void onImu(const hypha::testing::MessagePtr<Imu>& imu)
    {
        this->imus.push_back(*imu);
    }

    void onState(const hypha::testing::MessagePtr<hypha_msgs::NodeState>&)
    {
        ++this->states;
    }

    std::vector<PointCloud2>                           clouds;
    std::vector<std::chrono::system_clock::time_point> cloudTimes;
    std::vector<CustomMsg>                             customs;
    std::vector<Imu>                                   imus;
    std::size_t                                        states = 0;
};

/// A frame the node is expected to publish: the packets it holds, from the first packet's number.
struct Frame
{
    uint64_t firstPacket;
    uint64_t packets;
};

/// The frames of a stream of @p packets packets as the lidar's own timestamps cut them (the
/// synchronised mode of the driver, and the rule of its framing): a frame ends with the first
/// packet whose last point lies in a whole millisecond that is a multiple of the period, at
/// least 99 ms after the first point of the frame. The last, unfinished frame is not published.
std::vector<Frame> framesOf(uint64_t packets, int periodMs = 100)
{
    std::vector<Frame> frames;
    uint64_t           first = 0;
    for (uint64_t packet = 0; packet < packets; ++packet) {
        const int64_t lastPointNs = kStartNs + static_cast<int64_t>(packet) * kPacketNs + (kPointsPerPacket - 1) * kPointNs;
        const int64_t firstPointNs = kStartNs + static_cast<int64_t>(first) * kPacketNs;
        const bool    onTheLine = (lastPointNs / 1'000'000) % periodMs == 0;
        const bool    longEnough = lastPointNs - firstPointNs >= (periodMs - 1) * 1'000'000LL;
        if (onTheLine && longEnough) {
            frames.push_back({first, packet - first + 1});
            first = packet + 1;
        }
    }
    return frames;
}

double stampSeconds(const hypha_msgs::RosTime& stamp)
{
    return static_cast<double>(stamp.secs) + static_cast<double>(stamp.nsecs) * 1e-9;
}

int64_t stampNs(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000 + stamp.nsecs;
}

/// The key `name=` of the simulator's summary, as a number.
long summaryValue(const std::string& summary, const std::string& name)
{
    std::smatch found;
    EXPECT_TRUE(std::regex_search(summary, found, std::regex(name + "=(-?[0-9]+)"))) << name << " in\n" << summary;
    return found.size() > 1 ? std::stol(found[1]) : -1;
}

class DriverTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        const std::string host = hostAddress();
        ASSERT_NE(host, "127.0.0.1") << "no IPv4 network interface is up: the simulated lidar is at 127.0.0.1, "
                                        "and the SDK needs another address of this host";
        setenv("LIVOX_TEST_HOST_IP", host.c_str(), 1);
        this->bus = std::make_unique<hypha::testing::Bus>("livox_driver_test");
        this->cloud = this->bus->subscribe<PointCloud2>(
            hypha::Topic{"/livox/lidar"}, hypha::bind<&Received::onCloud>(this->received)
        );
        this->custom = this->bus->subscribe<CustomMsg>(
            hypha::Topic{"/livox/custom"}, hypha::bind<&Received::onCustom>(this->received)
        );
        this->imu = this->bus->subscribe<Imu>(hypha::Topic{"/livox/imu"}, hypha::bind<&Received::onImu>(this->received));
        this->state = this->bus->subscribe<hypha_msgs::NodeState>(
            hypha::Topic{"/livox_lidar_publisher/state"}, hypha::bind<&Received::onState>(this->received)
        );
    }

    /// The parameter file test/node.toml, with the replacements of the test.
    std::string config(const std::vector<std::pair<std::string, std::string>>& replacements = {})
    {
        std::string text = readFile(std::string(LIVOX_TEST_DIR) + "/node.toml");
        for (const auto& [from, to] : replacements) {
            text = replaced(text, from, to);
        }
        const std::string path = std::string(LIVOX_WORK_DIR) + "/driver_test.toml";
        std::ofstream(path) << text;
        return path;
    }

    void startSimulator(const std::vector<std::string>& options)
    {
        std::vector<std::string> arguments = {"--summary=" + this->summaryPath(), "--start-delay-ms=300"};
        arguments.insert(arguments.end(), options.begin(), options.end());
        this->simulator = std::make_unique<Process>(LIVOX_SIMULATOR, arguments, this->logPath("simulator"));
    }

    void startNode(const std::string& configPath)
    {
        this->node = std::make_unique<Process>(LIVOX_NODE, std::vector<std::string>{configPath}, this->logPath("node"));
    }

    void pump(double seconds)
    {
        const hypha::RunResult result = this->bus->runFor(hypha::Duration::fromSeconds(seconds));
        EXPECT_TRUE(result.ok());
    }

    /// Pumps the bus until @p done, the node ends, or @p seconds pass; @return whether @p done.
    template <typename Done>
    bool pumpUntil(Done done, double seconds)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            this->pump(0.05);
        }
        return done();
    }

    /// Runs the simulator with @p packets packets (by default one every millisecond) and the node on
    /// @p configPath until the node has published @p frames clouds, and a little longer; then ends
    /// both and reads what they wrote. With no @p frames it runs for the length of the stream.
    void runStream(uint64_t packets, const std::string& configPath, std::size_t frames, const std::vector<std::string>& options = {})
    {
        std::vector<std::string> arguments = {"--packets=" + std::to_string(packets), "--pace-ns=" + std::to_string(kSlowPaceNs)};
        arguments.insert(arguments.end(), options.begin(), options.end());
        this->startSimulator(arguments);
        this->startNode(configPath);
        // The node's start-up, then the stream.
        const double stream = static_cast<double>(packets) * static_cast<double>(paceNsOf(arguments)) * 1e-9;
        if (frames > 0) {
            const bool complete = this->pumpUntil(
                [&] { return this->received.clouds.size() + this->received.customs.size() >= frames; }, 40.0 + stream
            );
            EXPECT_TRUE(complete) << "the node published " << this->received.clouds.size() << " of " << frames << " frames";
        } else {
            this->pump(7.0 + stream);
        }
        this->pump(0.5);
        this->nodeStopSeconds = this->node->stop();
        this->nodeExit = this->node->exitCode;
        this->simulator->stop();
        this->summary = readFile(this->summaryPath());
        this->nodeLog = readFile(this->logPath("node"));
    }

    // The pace of the last --pace-ns of @p arguments.
    static int64_t paceNsOf(const std::vector<std::string>& arguments)
    {
        int64_t pace = kSlowPaceNs;
        for (const std::string& argument : arguments) {
            if (argument.starts_with("--pace-ns=")) {
                pace = std::stoll(argument.substr(10));
            }
        }
        return pace;
    }

    std::string logPath(const std::string& name) const
    {
        return std::string(LIVOX_WORK_DIR) + "/driver_test_" + name + ".log";
    }

    std::string summaryPath() const
    {
        return std::string(LIVOX_WORK_DIR) + "/driver_test_simulator.txt";
    }

    // Declared in the order of their use: each endpoint is destroyed before the node it belongs to.
    Received                                  received;
    std::unique_ptr<hypha::testing::Bus>              bus;
    hypha::testing::Subscriber<PointCloud2>            cloud;
    hypha::testing::Subscriber<CustomMsg>              custom;
    hypha::testing::Subscriber<Imu>                    imu;
    hypha::testing::Subscriber<hypha_msgs::NodeState>  state;
    std::unique_ptr<Process>                  simulator;
    std::unique_ptr<Process>                  node;
    std::string                               summary;
    std::string                               nodeLog;
    int                                       nodeExit = -1;
    double                                    nodeStopSeconds = 0.0;
};


}  // namespace

// Every frame of the stream arrives with the points and the stamp its packets give it, and nothing is
// lost on the way: the frames are the ones the stamps cut, in order, side by side with no point in
// two of them and none missing, no sequence is missing at the subscriber and the hand-over has
// dropped nothing.
TEST_F(DriverTest, EveryFrameOfTheStreamArrivesWithItsPointsAndStamp)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    ASSERT_GE(frames.size(), 5U);
    this->runStream(kPackets, this->config(), frames.size());

    EXPECT_EQ(this->nodeExit, 0);
    EXPECT_EQ(summaryValue(this->summary, "packets_sent"), static_cast<long>(kPackets));
    ASSERT_EQ(this->received.clouds.size(), frames.size());
    uint64_t pointsReceived = 0;
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const PointCloud2& cloud = this->received.clouds[index];
        EXPECT_EQ(cloud.width, frames[index].packets * kPointsPerPacket) << "frame " << index;
        EXPECT_EQ(cloud.height, 1U);
        EXPECT_EQ(cloud.point_step, kPointStep);
        EXPECT_EQ(cloud.row_step, cloud.width * kPointStep);
        EXPECT_EQ(cloud.data.size(), static_cast<std::size_t>(cloud.width) * kPointStep);
        EXPECT_EQ(cloud.header.frame_id, "livox_frame");
        EXPECT_TRUE(cloud.is_dense);
        EXPECT_EQ(stampNs(cloud.header.stamp), kStartNs + static_cast<int64_t>(frames[index].firstPacket) * kPacketNs) << "frame " << index;
        pointsReceived += cloud.width;
    }
    // The packets of the frames that were cut are all there; the rest waits in the unfinished frame.
    EXPECT_EQ(pointsReceived, (frames.back().firstPacket + frames.back().packets) * kPointsPerPacket);
    std::printf(
        "%zu frames of %lu to %lu points received, %lu points in all, of %ld sent\n", frames.size(),
        static_cast<unsigned long>(frames.front().packets * kPointsPerPacket), static_cast<unsigned long>(frames[1].packets * kPointsPerPacket),
        static_cast<unsigned long>(pointsReceived), summaryValue(this->summary, "points_sent")
    );
    EXPECT_EQ(this->cloud.missingSequences(), 0U);
    EXPECT_NE(this->nodeLog.find("hand-over: 0 messages dropped"), std::string::npos);
}

// The lidar at its own rate, 4,708 packets a second, for as long as LIVOX_TEST_PACKETS says (25,000
// packets, 5.3 s, unless the performance run sets it): every frame the stamps cut arrives, with the
// width they give it, so no packet was lost between the simulator's socket and the publisher, nothing
// is missing at the subscriber, and the hand-over has dropped nothing.
TEST_F(DriverTest, EveryFrameOfAStreamAtTheRateOfTheLidarArrives)
{
    const char*              fromEnvironment = getenv("LIVOX_TEST_PACKETS");
    const uint64_t           packets = fromEnvironment != nullptr ? std::stoull(fromEnvironment) : 25000;
    const std::vector<Frame> frames = framesOf(packets);
    this->runStream(packets, this->config(), frames.size(), {"--pace-ns=" + std::to_string(kPacketNs)});

    EXPECT_EQ(this->nodeExit, 0);
    ASSERT_EQ(this->received.clouds.size(), frames.size());
    for (std::size_t index = 0; index < frames.size(); ++index) {
        ASSERT_EQ(this->received.clouds[index].width, frames[index].packets * kPointsPerPacket) << "frame " << index;
        ASSERT_EQ(stampNs(this->received.clouds[index].header.stamp), kStartNs + static_cast<int64_t>(frames[index].firstPacket) * kPacketNs) << "frame " << index;
    }
    EXPECT_EQ(this->cloud.missingSequences(), 0U);
    EXPECT_EQ(this->imu.missingSequences(), 0U);
    EXPECT_NE(this->nodeLog.find("hand-over: 0 messages dropped"), std::string::npos);
    std::printf(
        "%zu frames of %lu packets sent, all received with their width; points sent %ld, imu sent %ld, imu received %zu\n",
        frames.size(), static_cast<unsigned long>(packets), summaryValue(this->summary, "points_sent"),
        summaryValue(this->summary, "imu_sent"), this->received.imus.size()
    );
}

// Each point is what the simulator sent: its position in meters, its reflectivity, tag and line,
// and its time, in a frame in the middle of the stream.
TEST_F(DriverTest, EveryPointOfAFrameIsWhatTheSimulatorSent)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    this->runStream(kPackets, this->config(), frames.size());

    ASSERT_EQ(this->received.clouds.size(), frames.size());
    const PointCloud2& cloud = this->received.clouds[3];
    const uint64_t     firstPoint = frames[3].firstPacket * kPointsPerPacket;
    for (uint32_t index = 0; index < cloud.width; ++index) {
        float          xyz[3];
        float          reflectivity = 0.0F;
        uint8_t        tag = 0;
        uint8_t        line = 0;
        double         timestamp = 0.0;
        const uint8_t* point = cloud.data.data() + static_cast<std::size_t>(index) * kPointStep;
        std::memcpy(xyz, point, 12);
        std::memcpy(&reflectivity, point + 12, 4);
        tag = point[16];
        line = point[17];
        std::memcpy(&timestamp, point + 18, 8);
        const uint64_t g = firstPoint + index;
        const PointMm  expected = pointOf(g);
        const int64_t  stampNs = kStartNs + static_cast<int64_t>(g / kPointsPerPacket) * kPacketNs
                              + static_cast<int64_t>(g % kPointsPerPacket) * kPointNs;
        ASSERT_EQ(xyz[0], static_cast<float>(expected.x / 1000.0)) << "point " << index;
        ASSERT_EQ(xyz[1], static_cast<float>(expected.y / 1000.0)) << "point " << index;
        ASSERT_EQ(xyz[2], static_cast<float>(expected.z / 1000.0)) << "point " << index;
        ASSERT_EQ(reflectivity, static_cast<float>(expected.reflectivity)) << "point " << index;
        ASSERT_EQ(tag, expected.tag) << "point " << index;
        ASSERT_EQ(static_cast<uint64_t>(line), g % kPointsPerPacket % 6) << "point " << index;
        ASSERT_EQ(timestamp, static_cast<double>(stampNs)) << "point " << index;
    }
}

// The 16 bit data type, in centimeters, comes out in meters too.
TEST_F(DriverTest, TheLowDataTypeArrivesInMeters)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    this->runStream(kPackets, this->config({{"pcl_data_type = 1", "pcl_data_type = 2"}}), frames.size());

    ASSERT_EQ(this->received.clouds.size(), frames.size());
    const PointCloud2& cloud = this->received.clouds[2];
    const uint64_t     firstPoint = frames[2].firstPacket * kPointsPerPacket;
    for (uint32_t index = 0; index < cloud.width; ++index) {
        float x = 0.0F;
        float y = 0.0F;
        std::memcpy(&x, cloud.data.data() + static_cast<std::size_t>(index) * kPointStep, 4);
        std::memcpy(&y, cloud.data.data() + static_cast<std::size_t>(index) * kPointStep + 4, 4);
        const PointMm expected = pointOf(firstPoint + index);
        ASSERT_EQ(x, static_cast<float>((expected.x / 10) / 100.0)) << "point " << index;
        ASSERT_EQ(y, static_cast<float>((expected.y / 10) / 100.0)) << "point " << index;
    }
}

// The custom message of the launch parameter xfer_format 1: the same frames, with the offset of
// each point from the time base, in place of the cloud.
TEST_F(DriverTest, TheCustomMessageCarriesTheSameFramesWithOffsetTimes)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    this->runStream(
        kPackets,
        this->config({
            {"[ports.outputs.points]\ntopic = \"/livox/lidar\"", "[ports.outputs.points]\ntopic = \"\""},
            {"[ports.outputs.custom_points]\ntopic = \"\"", "[ports.outputs.custom_points]\ntopic = \"/livox/custom\""},
        }),
        frames.size()
    );

    EXPECT_TRUE(this->received.clouds.empty());
    ASSERT_EQ(this->received.customs.size(), frames.size());
    const CustomMsg& message = this->received.customs[1];
    EXPECT_EQ(message.timebase, static_cast<uint64_t>(kStartNs + static_cast<int64_t>(frames[1].firstPacket) * kPacketNs));
    EXPECT_EQ(message.point_num, frames[1].packets * kPointsPerPacket);
    ASSERT_EQ(message.points.size(), message.point_num);
    EXPECT_EQ(message.lidar_id, 0x7F);  // the low byte of 127.0.0.1 as the SDK counts it
    for (std::size_t index = 0; index < message.points.size(); ++index) {
        const uint64_t g = frames[1].firstPacket * kPointsPerPacket + index;
        const int64_t  offset = static_cast<int64_t>(index / kPointsPerPacket) * kPacketNs + static_cast<int64_t>(index % kPointsPerPacket) * kPointNs;
        ASSERT_EQ(message.points[index].offset_time, static_cast<uint32_t>(offset)) << index;
        ASSERT_EQ(message.points[index].x, static_cast<float>(pointOf(g).x / 1000.0)) << index;
        ASSERT_EQ(message.points[index].reflectivity, pointOf(g).reflectivity) << index;
        ASSERT_EQ(message.points[index].tag, pointOf(g).tag) << index;
    }
}

// The IMU samples: as many as the simulator sent by the stamp of the last packet, each with its stamp
// and its six values.
TEST_F(DriverTest, EveryImuSampleArrivesWithItsStampAndValues)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    this->runStream(kPackets, this->config(), frames.size());

    const std::size_t expected = static_cast<std::size_t>(((kPackets - 1) * kPacketNs) / kImuPeriodNs) + 1;
    EXPECT_EQ(summaryValue(this->summary, "imu_sent"), static_cast<long>(expected));
    ASSERT_EQ(this->received.imus.size(), expected);
    for (std::size_t index = 0; index < expected; ++index) {
        const Imu&      imu = this->received.imus[index];
        const ImuSample sample = imuOf(index);
        ASSERT_EQ(stampNs(imu.header.stamp), kStartNs + static_cast<int64_t>(index) * kImuPeriodNs) << index;
        ASSERT_EQ(imu.header.frame_id, "livox_frame");
        ASSERT_EQ(imu.angular_velocity.x, sample.gyro[0]) << index;
        ASSERT_EQ(imu.angular_velocity.y, sample.gyro[1]) << index;
        ASSERT_EQ(imu.angular_velocity.z, sample.gyro[2]) << index;
        ASSERT_EQ(imu.linear_acceleration.x, sample.acc[0]) << index;
        ASSERT_EQ(imu.linear_acceleration.z, sample.acc[2]) << index;
    }
    EXPECT_EQ(this->imu.missingSequences(), 0U);
}

// What the node asked of the lidar, as the lidar saw it: where to send (this host, the ports of the
// configuration), the settings of [lidar_config], the work mode normal and the IMU on.
TEST_F(DriverTest, TheLidarIsConfiguredAsTheParameterFileSays)
{
    const std::vector<Frame> frames = framesOf(kPackets);
    this->runStream(
        kPackets,
        this->config({{"blind_spot_set = 50", "blind_spot_set = 120"}, {"pattern_mode = 0", "pattern_mode = 1"}}),
        frames.size()
    );

    const std::string host = hostAddress();
    in_addr           address{};
    inet_pton(AF_INET, host.c_str(), &address);
    const auto bytes = [&](int index) { return std::to_string((address.s_addr >> (8 * index)) & 0xFF); };
    // key 0x0006: the destination of the points: the host, port 57000 twice (0xDEA8 is 57000 in two bytes).
    EXPECT_NE(this->summary.find("key 0x0006 = " + bytes(0) + " " + bytes(1) + " " + bytes(2) + " " + bytes(3) + " 168 222 168 222"), std::string::npos) << this->summary;
    EXPECT_NE(this->summary.find("key 0x0007 = " + bytes(0) + " " + bytes(1) + " " + bytes(2) + " " + bytes(3) + " 144 226 144 226"), std::string::npos) << this->summary;
    EXPECT_NE(this->summary.find("key 0x0000 = 1\n"), std::string::npos);  // the data type
    EXPECT_NE(this->summary.find("key 0x0001 = 1\n"), std::string::npos);  // the pattern
    EXPECT_NE(this->summary.find("key 0x0013 = 120 0 0 0\n"), std::string::npos);  // the blind spot, 120 cm
    std::string zeros;
    for (int index = 0; index < 24; ++index) {
        zeros += " 0";
    }
    EXPECT_NE(this->summary.find("key 0x0012 =" + zeros + "\n"), std::string::npos);  // the attitude: 24 bytes of the extrinsic
    EXPECT_NE(this->summary.find("key 0x001A = 1\n"), std::string::npos);  // the work mode: normal
    EXPECT_NE(this->summary.find("key 0x001C = 1\n"), std::string::npos);  // the IMU: on
}

// A set command that the lidar does not acknowledge is sent again when the SDK's timeout has passed, until
// it is: the acknowledgements of the data type and the scan pattern are not sent, the lidar starts
// to stream when both are repeated and acknowledged, and every frame comes.
TEST_F(DriverTest, ACommandThatIsNotAcknowledgedIsSentAgain)
{
    const std::vector<Frame> frames = framesOf(1000);
    this->runStream(1000, this->config(), frames.size(), {"--drop-acks=2", "--start-delay-ms=2500"});

    EXPECT_EQ(summaryValue(this->summary, "acks_dropped"), 2);
    EXPECT_NE(this->nodeLog.find("timeout, handle:"), std::string::npos) << this->nodeLog;
    EXPECT_EQ(this->received.clouds.size(), frames.size());
}

// Without the synchronised clock the points are stamped with the time the host received them, and
// the frames are cut by the clock of the host: about 10 a second, every point in one of them
// but the last few.
TEST_F(DriverTest, UnsynchronisedPointsAreStampedWithTheClockOfTheHost)
{
    const auto before = std::chrono::system_clock::now();
    this->runStream(kPackets, this->config(), 0, {"--time-type=0"});
    const auto after = std::chrono::system_clock::now();

    ASSERT_GE(this->received.clouds.size(), 4U);
    uint64_t points = 0;
    for (const PointCloud2& cloud : this->received.clouds) {
        const double secondsSinceEpoch = stampSeconds(cloud.header.stamp);
        EXPECT_GE(secondsSinceEpoch, std::chrono::duration<double>(before.time_since_epoch()).count());
        EXPECT_LE(secondsSinceEpoch, std::chrono::duration<double>(after.time_since_epoch()).count());
        points += cloud.width;
    }
    // One period of the host's clock is 100 packets at a pace of 1 ms.
    EXPECT_LE(points, kPackets * kPointsPerPacket);
    EXPECT_GE(points + 150 * kPointsPerPacket, kPackets * kPointsPerPacket);
    EXPECT_NE(this->nodeLog.find("hand-over: 0 messages dropped"), std::string::npos);
}

// A lidar that the parameter file does not name is configured nowhere and published nowhere.
TEST_F(DriverTest, ALidarOfAnotherAddressIsNotPublished)
{
    this->startSimulator({"--packets=3000", "--pace-ns=1000000"});
    this->startNode(this->config({{"ip = \"127.0.0.1\"", "ip = \"127.0.0.9\""}}));
    this->pumpUntil([&] { return !this->received.clouds.empty(); }, 12.0);
    this->nodeStopSeconds = this->node->stop();
    this->simulator->stop();

    EXPECT_TRUE(this->received.clouds.empty());
    EXPECT_TRUE(this->received.imus.empty());
    const std::string log = readFile(this->logPath("node"));
    EXPECT_NE(log.find("found lidar not defined in the user-defined config"), std::string::npos) << log;
}

// A cloud above max_points_per_frame is refused by the node, which says so and runs on.
TEST_F(DriverTest, AFrameAboveItsBoundIsRefusedAndTheNodeRunsOn)
{
    this->runStream(1500, this->config({{"max_points_per_frame = 100_000", "max_points_per_frame = 1000"}}), 0);

    EXPECT_EQ(this->nodeExit, 0);
    EXPECT_TRUE(this->received.clouds.empty());
    EXPECT_NE(this->nodeLog.find("points not sent: TooLarge"), std::string::npos) << this->nodeLog;
}

// No lidar on the network: the node reports its state, publishes nothing, and ends on SIGTERM.
TEST_F(DriverTest, ANodeWaitingForItsLidarReportsItsStateAndEndsOnTerminate)
{
    this->startNode(this->config());
    EXPECT_TRUE(this->pumpUntil([&] { return this->received.states > 0; }, 10.0));
    this->pump(2.5);  // two rounds of the SDK's search for lidars
    EXPECT_TRUE(this->node->alive());
    this->nodeStopSeconds = this->node->stop();

    EXPECT_EQ(this->node->exitCode, 0);
    EXPECT_LT(this->nodeStopSeconds, 5.0);
    EXPECT_TRUE(this->received.clouds.empty());
}

// SIGTERM while the lidar streams: the node ends with status 0, in good time, and stops publishing.
TEST_F(DriverTest, TerminateEndsTheNodeWhileItStreams)
{
    this->startSimulator({"--pace-ns=1000000"});  // until it is stopped
    this->startNode(this->config());
    ASSERT_TRUE(this->pumpUntil([&] { return this->received.clouds.size() >= 2; }, 30.0));
    this->nodeStopSeconds = this->node->stop();
    const std::size_t atTheEnd = this->received.clouds.size();
    this->pump(1.0);

    EXPECT_EQ(this->node->exitCode, 0);
    EXPECT_LT(this->nodeStopSeconds, 5.0) << "the node took " << this->nodeStopSeconds << " s to end";
    EXPECT_LE(this->received.clouds.size(), atTheEnd + 1);
}
