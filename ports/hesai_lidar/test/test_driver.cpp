// The tests of the driver node on a bus. The upstream node has no tests of its own, so these are
// new. The node runs as its own process on the synthetic PandarXT-32 capture of
// test/make_xt32_pcap.py at the rate of the sensor, and the test joins the bus as a node of its
// own and receives what the node publishes. The domain is that of the test (hypha_add_test).
//
// The capture holds 6 frames of 250 packets. The SDK takes the first packet to find the model,
// so the first frame it builds has 249 packets, and the sixth, which no seventh frame follows, is
// never complete: 5 clouds in all, the first of 63744 points and the others of 64000.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <hypha_msgs/NodeState.h>

#include <hesai_ros_driver/LossPacket.h>
#include <hesai_ros_driver/UdpFrame.h>
#include <hesai_ros_driver/UdpPacket.h>
#include <sensor_msgs/PointCloud2.h>


#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

extern char** environ;

namespace {

using hesai_ros_driver::LossPacket;
using hesai_ros_driver::UdpFrame;
using hesai_ros_driver::UdpPacket;
using sensor_msgs::PointCloud2;

// What make_xt32_pcap.py writes.
constexpr int      kChannels = 32;
constexpr int      kBlocks = 8;
constexpr int      kPacketsPerFrame = 250;
constexpr int      kPointsPerPacket = kChannels * kBlocks;
constexpr int      kPacketBytes = 1080;
constexpr int      kFrames = 6;
constexpr int      kCloudsInTheCapture = kFrames - 1;
constexpr double   kBaseSeconds = 1'700'000'000.0;
constexpr double   kFrameSeconds = 0.1;
constexpr double   kPacketSeconds = 0.0004;
constexpr uint32_t kPointStep = 26;

// The values of the capture.
double distanceOf(int channel, int block)
{
    return (1000 + 10 * channel + block) * 0.004;
}

int reflectivityOf(int packet, int block, int channel)
{
    return (7 * packet + 3 * block + channel) % 256;
}

double stampOf(const hypha_msgs::RosTime& stamp)
{
    return static_cast<double>(stamp.secs) + static_cast<double>(stamp.nsecs) * 1e-9;
}

/// A node of this port as a process, with its output in a file. The node ends by itself at the
/// end of the pcap, or when stop() sends SIGINT, which ends the run as Ctrl-C does.
class NodeProcess
{
  public:
    NodeProcess(const std::string& config, const std::string& output)
    {
        posix_spawn_file_actions_t files;
        posix_spawn_file_actions_init(&files);
        posix_spawn_file_actions_addopen(&files, 1, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&files, 1, 2);
        // The node gets the default SIGINT disposition, whatever the test inherited.
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        sigset_t interrupt;
        sigemptyset(&interrupt);
        sigaddset(&interrupt, SIGINT);
        posix_spawnattr_setsigdefault(&attributes, &interrupt);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);
        const char* program = HESAI_DRIVER_NODE;
        char*       argv[] = {const_cast<char*>(program), const_cast<char*>(config.c_str()), nullptr};
        this->running = posix_spawn(&this->pid, program, &files, &attributes, argv, environ) == 0;
        posix_spawnattr_destroy(&attributes);
        posix_spawn_file_actions_destroy(&files);
    }

    ~NodeProcess()
    {
        this->stop();
    }

    /// @return True while the node runs. Once it has ended, its exit status is in exitCode().
    bool alive()
    {
        if (!this->running) {
            return false;
        }
        int status = 0;
        if (waitpid(this->pid, &status, WNOHANG) == this->pid) {
            this->running = false;
            this->exitCode = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        }
        return this->running;
    }

    void interrupt()
    {
        kill(this->pid, SIGINT);
    }

    /// Ends the node as Ctrl-C does, and waits up to 10 s.
    void stop()
    {
        if (!this->alive()) {
            return;
        }
        this->interrupt();
        for (int waited = 0; waited < 100 && this->alive(); ++waited) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (this->running) {
            kill(this->pid, SIGKILL);
            waitpid(this->pid, nullptr, 0);
            this->running = false;
        }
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
    }

    void onLoss(const hypha::testing::MessagePtr<LossPacket>& loss)
    {
        this->losses.push_back(*loss);
    }

    void onFrame(const hypha::testing::MessagePtr<UdpFrame>& frame)
    {
        this->frames.push_back(*frame);
    }

    void onPacket(const hypha::testing::MessagePtr<UdpPacket>&)
    {
        ++this->packets;
    }

    std::vector<PointCloud2> clouds;
    std::vector<LossPacket>  losses;
    std::vector<UdpFrame>    frames;
    std::size_t              packets = 0;
};

std::string readFile(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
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

class DriverTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        // Unless the environment names others (test/performance.sh plays a longer capture).
        setenv("HESAI_TEST_DIR", HESAI_TEST_DIR, 0);
        setenv("HESAI_TEST_PCAP", HESAI_TEST_PCAP, 0);
        this->bus = std::make_unique<hypha::testing::Bus>("hesai_driver_test");
        this->cloud = this->bus->subscribe<PointCloud2>(
            hypha::Topic{"/lidar_points"}, hypha::bind<&Received::onCloud>(this->received)
        );
        this->loss = this->bus->subscribe<LossPacket>(
            hypha::Topic{"/lidar_packets_loss"}, hypha::bind<&Received::onLoss>(this->received)
        );
        this->frame = this->bus->subscribe<UdpFrame>(
            hypha::Topic{"/lidar_packets"}, hypha::bind<&Received::onFrame>(this->received)
        );
        this->packet = this->bus->subscribe<UdpPacket>(
            hypha::Topic{"/lidar_every_packet"}, hypha::bind<&Received::onPacket>(this->received),
            hypha::queueSize(256)  // a frame of 250 packets comes at once; the old policy of the topic held 512
        );
    }

    /// The parameter file test/pcap_node.toml, with the replacements of the test.
    std::string config(const std::vector<std::pair<std::string, std::string>>& replacements = {})
    {
        std::string text = readFile(std::string(HESAI_TEST_DIR) + "/pcap_node.toml");
        for (const auto& [from, to] : replacements) {
            text = replaced(text, from, to);
        }
        const std::string path = std::string(HESAI_TEST_WORK_DIR) + "/driver_test.toml";
        std::ofstream(path) << text;
        return path;
    }

    /// Runs the node on @p configPath to its end (up to @p seconds), receiving what it sends.
    void runToTheEnd(const std::string& configPath, double seconds = 60.0)
    {
        NodeProcess node(configPath, this->outputPath());
        const auto  deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (node.alive() && std::chrono::steady_clock::now() < deadline) {
            this->pump(0.05);
        }
        this->pump(0.2);
        node.stop();
        this->exitCode = node.exitCode;
    }

    void pump(double seconds)
    {
        const hypha::RunResult result = this->bus->runFor(hypha::Duration::fromSeconds(seconds));
        EXPECT_TRUE(result.ok());
    }

    std::string outputPath() const
    {
        return std::string(HESAI_TEST_WORK_DIR) + "/driver_test.log";
    }

    // Declared in the order of their use: each endpoint is destroyed before the node it belongs to.
    Received                      received;
    std::unique_ptr<hypha::testing::Bus>  bus;
    hypha::testing::Subscriber<PointCloud2> cloud;
    hypha::testing::Subscriber<LossPacket> loss;
    hypha::testing::Subscriber<UdpFrame>   frame;
    hypha::testing::Subscriber<UdpPacket>  packet;
    int                           exitCode = -1;
};

}  // namespace

// Every cloud of the capture arrives, with the size and the stamp its packets give it, and nothing
// is lost on the way: no sequence missing at the subscriber, no message dropped by the hand-over.
TEST_F(DriverTest, EveryCloudOfTheCaptureArrivesWithItsSizeAndStamp)
{
    this->runToTheEnd(this->config());

    EXPECT_EQ(this->exitCode, 0);
    ASSERT_EQ(this->received.clouds.size(), static_cast<std::size_t>(kCloudsInTheCapture));
    for (std::size_t index = 0; index < this->received.clouds.size(); ++index) {
        const PointCloud2& cloud = this->received.clouds[index];
        const uint32_t     packets = index == 0 ? kPacketsPerFrame - 1 : kPacketsPerFrame;
        EXPECT_EQ(cloud.width, packets * kPointsPerPacket) << "cloud " << index;
        EXPECT_EQ(cloud.height, 1U);
        EXPECT_EQ(cloud.point_step, kPointStep);
        EXPECT_EQ(cloud.row_step, cloud.width * kPointStep);
        EXPECT_EQ(cloud.data.size(), static_cast<std::size_t>(cloud.width) * kPointStep);
        EXPECT_EQ(cloud.header.frame_id, "hesai_lidar");
        EXPECT_FALSE(cloud.is_dense);
        // The first cloud starts with the second packet of the capture.
        const double start = kBaseSeconds + static_cast<double>(index) * kFrameSeconds + (index == 0 ? kPacketSeconds : 0.0);
        EXPECT_NEAR(stampOf(cloud.header.stamp), start, 1e-6) << "cloud " << index;
    }
    EXPECT_EQ(this->cloud.missingSequences(), 0U);
    EXPECT_NE(readFile(this->outputPath()).find("hand-over: 0 messages dropped"), std::string::npos);
}

// The cloud carries the fields of the upstream node, one after the other.
TEST_F(DriverTest, TheCloudHasTheSixFieldsOfTheUpstreamNode)
{
    this->runToTheEnd(this->config());

    ASSERT_FALSE(this->received.clouds.empty());
    const std::vector<sensor_msgs::PointField>& fields = this->received.clouds.front().fields;
    struct Expected
    {
        const char* name;
        uint32_t    offset;
        uint8_t     datatype;
    };
    const std::vector<Expected> expected = {
        {"x", 0, sensor_msgs::PointField::FLOAT32},      {"y", 4, sensor_msgs::PointField::FLOAT32},
        {"z", 8, sensor_msgs::PointField::FLOAT32},      {"intensity", 12, sensor_msgs::PointField::FLOAT32},
        {"ring", 16, sensor_msgs::PointField::UINT16},   {"timestamp", 18, sensor_msgs::PointField::FLOAT64}};
    ASSERT_EQ(fields.size(), expected.size());
    for (std::size_t index = 0; index < expected.size(); ++index) {
        EXPECT_EQ(fields[index].name, expected[index].name);
        EXPECT_EQ(fields[index].offset, expected[index].offset);
        EXPECT_EQ(fields[index].datatype, expected[index].datatype);
        EXPECT_EQ(fields[index].count, 1U);
    }
}

// Each point is what the packet of the capture says: its ring, intensity, range and time.
TEST_F(DriverTest, EveryPointOfAFullCloudIsWhatTheCaptureSays)
{
    this->runToTheEnd(this->config());

    ASSERT_EQ(this->received.clouds.size(), static_cast<std::size_t>(kCloudsInTheCapture));
    const PointCloud2& cloud = this->received.clouds[2];
    ASSERT_EQ(cloud.width, static_cast<uint32_t>(kPacketsPerFrame * kPointsPerPacket));
    for (int packet = 0; packet < kPacketsPerFrame; ++packet) {
        for (int block = 0; block < kBlocks; ++block) {
            for (int channel = 0; channel < kChannels; ++channel) {
                const std::size_t index = static_cast<std::size_t>(packet * kPointsPerPacket + block * kChannels + channel);
                float             xyz[3];
                float             intensity = 0.0F;
                uint16_t          ring = 0;
                double            timestamp = 0.0;
                const uint8_t*    point = cloud.data.data() + index * kPointStep;
                std::memcpy(xyz, point, 12);
                std::memcpy(&intensity, point + 12, 4);
                std::memcpy(&ring, point + 16, 2);
                std::memcpy(&timestamp, point + 18, 8);
                const double range = std::sqrt(static_cast<double>(xyz[0]) * xyz[0] + static_cast<double>(xyz[1]) * xyz[1] + static_cast<double>(xyz[2]) * xyz[2]);
                ASSERT_NEAR(range, distanceOf(channel, block), 2e-3) << "point " << index;
                ASSERT_EQ(ring, channel) << "point " << index;
                ASSERT_EQ(static_cast<int>(intensity), reflectivityOf(packet, block, channel)) << "point " << index;
                ASSERT_NEAR(timestamp, kBaseSeconds + 2 * kFrameSeconds + packet * kPacketSeconds, 1e-6) << "point " << index;
            }
        }
    }
}

// The packet loss report follows each cloud; a capture with no gap in its sequence numbers has no loss.
TEST_F(DriverTest, ACaptureWithoutGapsReportsNoPacketLoss)
{
    this->runToTheEnd(this->config());

    ASSERT_EQ(this->received.losses.size(), static_cast<std::size_t>(kCloudsInTheCapture));
    EXPECT_EQ(this->received.losses.back().total_packet_loss_count, 0U);
    EXPECT_GT(this->received.losses.back().total_packet_count, 0U);
}

// Three sequence numbers skipped in the file are three packets lost, counted by the SDK and sent.
TEST_F(DriverTest, SkippedSequenceNumbersAreReportedAsLostPackets)
{
    this->runToTheEnd(this->config({{"${HESAI_TEST_PCAP}", HESAI_TEST_PCAP_WITH_LOSS}}));

    ASSERT_EQ(this->received.losses.size(), static_cast<std::size_t>(kCloudsInTheCapture));
    EXPECT_EQ(this->received.losses.back().total_packet_loss_count, 3U);
}

// The raw packets, per frame and one by one, as the upstream node sends them when they are on.
TEST_F(DriverTest, TheRawPacketsAreSentWhenTheirTopicsAreSet)
{
    this->runToTheEnd(this->config({
        {"handover_depth = 10", "handover_depth = 1000"},
        {"[ports.outputs.packets]\ntopic = \"\"", "[ports.outputs.packets]\ntopic = \"/lidar_packets\""},
        {"[ports.outputs.every_packet]\ntopic = \"\"", "[ports.outputs.every_packet]\ntopic = \"/lidar_every_packet\""},
    }));

    ASSERT_EQ(this->received.frames.size(), static_cast<std::size_t>(kCloudsInTheCapture));
    for (std::size_t index = 0; index < this->received.frames.size(); ++index) {
        const UdpFrame& frame = this->received.frames[index];
        EXPECT_EQ(frame.packets.size(), static_cast<std::size_t>(index == 0 ? kPacketsPerFrame - 1 : kPacketsPerFrame));
        for (const UdpPacket& packet : frame.packets) {
            ASSERT_EQ(packet.size, static_cast<uint32_t>(kPacketBytes));
            ASSERT_EQ(packet.data.size(), static_cast<std::size_t>(kPacketBytes));
        }
        EXPECT_EQ(frame.header.frame_id, "hesai_lidar");
    }
    // Every packet but the first, which the SDK keeps to find the model.
    EXPECT_EQ(this->received.packets, static_cast<std::size_t>(kFrames * kPacketsPerFrame - 1));
}

// A cloud above cloud_max_bytes is refused by the node, which says so and runs on.
TEST_F(DriverTest, ACloudAboveItsBoundIsRefusedAndTheNodeRunsOn)
{
    this->runToTheEnd(this->config({{"cloud_max_bytes = 1_800_000", "cloud_max_bytes = 1_000_000"}}));

    EXPECT_EQ(this->exitCode, 0);
    EXPECT_TRUE(this->received.clouds.empty());
    EXPECT_NE(readFile(this->outputPath()).find("points not sent: TooLarge"), std::string::npos);
}

// The capture played as fast as the SDK reads it, into a hand-over of depth 2: every cloud the SDK
// made is received, or lost and counted, at the hand-over (the node's last log line) or at the
// subscriber (missingSequences()). Nothing is asserted about how many are lost: that is the speed
// of the host.
TEST_F(DriverTest, EveryCloudOfAFastPlayIsReceivedOrCounted)
{
    this->runToTheEnd(this->config({
        {"pcap_play_synchronization = true", "pcap_play_synchronization = false"},
        {"handover_depth = 10", "handover_depth = 2"},
        {"[ports.outputs.packet_loss]\ntopic = \"/lidar_packets_loss\"", "[ports.outputs.packet_loss]\ntopic = \"\""},
    }));

    const std::string log = readFile(this->outputPath());
    std::size_t       made = 0;
    for (std::size_t at = log.find("raw frame:"); at != std::string::npos; at = log.find("raw frame:", at + 1)) {
        ++made;
    }
    std::smatch dropped;
    ASSERT_TRUE(std::regex_search(log, dropped, std::regex("hand-over: ([0-9]+) messages dropped")));
    const std::size_t atTheHandover = std::stoul(dropped[1]);
    std::printf(
        "made %zu clouds: received %zu, lost at the subscriber %lu, dropped by the hand-over %zu\n", made,
        this->received.clouds.size(), static_cast<unsigned long>(this->cloud.missingSequences()), atTheHandover
    );
    EXPECT_EQ(this->exitCode, 0);
    EXPECT_GT(made, 0U);
    EXPECT_EQ(this->received.clouds.size() + this->cloud.missingSequences() + atTheHandover, made);
}

// Ctrl-C while the capture still plays ends the node with exit status 0.
TEST_F(DriverTest, InterruptEndsTheNodeWhileItPlays)
{
    const std::string path = this->config({{"pcap_play_in_loop = false", "pcap_play_in_loop = true"}});
    NodeProcess       node(path, this->outputPath());
    while (node.alive() && this->received.clouds.size() < 2) {
        this->pump(0.05);
    }
    ASSERT_TRUE(node.alive());
    node.interrupt();
    for (int waited = 0; waited < 100 && node.alive(); ++waited) {
        this->pump(0.1);
    }
    EXPECT_FALSE(node.alive());
    EXPECT_EQ(node.exitCode, 0);
}

// A live source with no lidar: the SDK waits for the first packet, and the node meanwhile reports
// its state and ends on Ctrl-C.
TEST_F(DriverTest, ALiveSourceWaitingForItsLidarReportsItsStateAndEndsOnInterrupt)
{
    struct States
    {
        void onState(const hypha::testing::MessagePtr<hypha_msgs::NodeState>&)
        {
            ++this->count;
        }

        std::size_t count = 0;
    } states;
    hypha::testing::Subscriber<hypha_msgs::NodeState> state = this->bus->subscribe<hypha_msgs::NodeState>(
        hypha::Topic{"/hesai_ros_driver_node/state"}, hypha::bind<&States::onState>(states)
    );
    const std::string path = this->config({
        {"source_type = 2", "source_type = 1"},
        {"[node]\nname = \"hesai_ros_driver_node\"",
         "[node]\nname = \"hesai_ros_driver_node\"\n\n[lidar_udp_type]\nuse_ptc_connected = false\n"
         "udp_port = 2399\ndevice_ip_address = \"\"\nhost_ip_address = \"\"\nmulticast_ip_address = \"\""},
    });
    NodeProcess node(path, this->outputPath());
    for (int waited = 0; waited < 100 && states.count == 0 && node.alive(); ++waited) {
        this->pump(0.05);
    }
    EXPECT_TRUE(node.alive());
    EXPECT_GT(states.count, 0U);
    node.interrupt();
    for (int waited = 0; waited < 100 && node.alive(); ++waited) {
        this->pump(0.1);
    }
    EXPECT_FALSE(node.alive());
    EXPECT_EQ(node.exitCode, 0);
    EXPECT_TRUE(this->received.clouds.empty());
}
