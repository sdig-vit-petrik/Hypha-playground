// The hertz tests of ros-drivers/velodyne (tests/pcap_node_hertz.test, pcap_32e_node_hertz.test
// and pcap_vlp16_node_hertz.test), one per model. velodyne_node runs on a capture of the
// sensor's data port, and this process measures the rate of velodyne_packets with the
// upstream values: 10 Hz within 3 Hz, over 5 s after a wait of 2 s. The diagnostics cases of the
// same files measure diagnostics: 1 Hz within 0.5 Hz, with the status of velodyne_packets.
//
// The upstream tests replay downloaded captures (class.pcap, 32e.pcap, vlp16.pcap). Those are
// large and not in the repository, so the capture is generated here: Ethernet, IPv4 and UDP
// frames to port 2368, each carrying one Velodyne packet of 1206 bytes.

#include <diagnostic_msgs/DiagnosticArray.h>
#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <velodyne_msgs/VelodyneScan.h>

#include <gtest/gtest.h>

#include <signal.h>
#include <spawn.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

extern char** environ;

namespace {

constexpr std::size_t kPacketBytes = 1206;   // velodyne_msgs/VelodynePacket data
constexpr std::size_t kCapturePackets = 10;  // the capture is replayed in a loop
constexpr double kHz = 10.0;                 // the upstream rate of the scans
constexpr double kHzError = 3.0;             // the upstream tolerance
constexpr double kWaitTime = 2.0;            // seconds before the window
constexpr double kTestDuration = 5.0;        // seconds of the window
constexpr double kDiagnosticsHz = 1.0;       // the upstream rate of the diagnostics
constexpr double kDiagnosticsHzError = 0.5;  // its tolerance

std::string gModel;

/// Appends the low @p width bytes of @p value, most significant first when @p bigEndian.
void appendBytes(std::vector<uint8_t>& out, uint32_t value, std::size_t width, bool bigEndian)
{
    for (std::size_t i = 0; i < width; ++i) {
        const std::size_t shift = bigEndian ? 8 * (width - 1 - i) : 8 * i;
        out.push_back(static_cast<uint8_t>(value >> shift));
    }
}

/// One Ethernet frame: IPv4 and UDP to the data port, with a Velodyne packet as payload.
std::vector<uint8_t> udpFrame(uint32_t index)
{
    constexpr uint16_t kDataPort = 2368;
    const uint32_t     udpLength = 8 + kPacketBytes;

    std::vector<uint8_t> frame = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};  // destination
    frame.insert(frame.end(), {0x02, 0x00, 0x00, 0x00, 0x00, 0x02});    // source
    appendBytes(frame, 0x0800, 2, true);                                // IPv4

    frame.push_back(0x45);                                // version 4, 5 words of header
    frame.push_back(0x00);                                // service
    appendBytes(frame, 20 + udpLength, 2, true);          // total length
    appendBytes(frame, 0, 2, true);                       // identification
    appendBytes(frame, 0x4000, 2, true);                  // do not fragment
    frame.push_back(64);                                  // time to live
    frame.push_back(17);                                  // UDP
    appendBytes(frame, 0, 2, true);                       // checksum: not read by the reader
    frame.insert(frame.end(), {192, 168, 1, 201});        // the sensor
    frame.insert(frame.end(), {192, 168, 1, 100});        // this host

    appendBytes(frame, kDataPort, 2, true);               // UDP source port
    appendBytes(frame, kDataPort, 2, true);               // UDP destination port
    appendBytes(frame, udpLength, 2, true);
    appendBytes(frame, 0, 2, true);

    // Velodyne payload: 12 data blocks of 100 bytes, each with flag 0xFFEE and an azimuth in
    // hundredths of a degree, then 6 bytes of trailer.
    std::vector<uint8_t> payload(kPacketBytes, 0);
    for (uint32_t block = 0; block < 12; ++block) {
        const std::size_t offset = 100 * block;
        const uint32_t    azimuth = ((index * 12 + block) * 30) % 36000;
        payload[offset] = 0xFF;
        payload[offset + 1] = 0xEE;
        payload[offset + 2] = static_cast<uint8_t>(azimuth & 0xFF);
        payload[offset + 3] = static_cast<uint8_t>((azimuth >> 8) & 0xFF);
    }
    frame.insert(frame.end(), payload.begin(), payload.end());
    return frame;
}

/// Writes a libpcap capture of kCapturePackets sensor frames.
void writeCapture(const std::filesystem::path& path)
{
    std::vector<uint8_t> file;
    appendBytes(file, 0xa1b2c3d4, 4, false);  // magic: microsecond stamps, file byte order
    appendBytes(file, 2, 2, false);           // version 2.4
    appendBytes(file, 4, 2, false);
    appendBytes(file, 0, 4, false);           // time zone
    appendBytes(file, 0, 4, false);           // accuracy of stamps
    appendBytes(file, 65535, 4, false);       // snapshot length
    appendBytes(file, 1, 4, false);           // link type: Ethernet
    for (uint32_t index = 0; index < kCapturePackets; ++index) {
        const std::vector<uint8_t> frame = udpFrame(index);
        appendBytes(file, 1700000000 + index, 4, false);  // seconds
        appendBytes(file, 0, 4, false);                   // microseconds
        appendBytes(file, static_cast<uint32_t>(frame.size()), 4, false);
        appendBytes(file, static_cast<uint32_t>(frame.size()), 4, false);
        file.insert(file.end(), frame.begin(), frame.end());
    }
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
}

/// Counts the scans of velodyne_packets as they arrive.
class ScanCounter
{
  public:
    void onScan(const hypha::testing::MessagePtr<velodyne_msgs::VelodyneScan>&)
    {
        ++this->count_;
    }

    void reset()
    {
        this->count_ = 0;
    }

    std::size_t count() const
    {
        return this->count_;
    }

  private:
    std::size_t count_ = 0;
};

/// Counts the diagnostic arrays, and those with the status of velodyne_packets.
class DiagnosticsCounter
{
  public:
    void onArray(const hypha::testing::MessagePtr<diagnostic_msgs::DiagnosticArray>& array)
    {
        ++this->arrays_;
        for (const diagnostic_msgs::DiagnosticStatus& status : array->status) {
            if (status.name.find("velodyne_packets") != std::string::npos && status.hardware_id.starts_with("Velodyne ")) {
                ++this->withTopic_;
            }
        }
    }

    void reset()
    {
        this->arrays_ = 0;
        this->withTopic_ = 0;
    }

    std::size_t arrays() const
    {
        return this->arrays_;
    }

    std::size_t withTopic() const
    {
        return this->withTopic_;
    }

  private:
    std::size_t arrays_ = 0;
    std::size_t withTopic_ = 0;
};

/// Starts velodyne_node with @p parameterFile. The child inherits this process's environment
/// (the test model and capture) and its bus domain.
pid_t startNode(const std::string& parameterFile)
{
    const std::string executable = VELODYNE_NODE_EXECUTABLE;
    std::vector<std::string> arguments = {executable, parameterFile};
    std::vector<char*>       argv;
    for (std::string& argument : arguments) {
        argv.push_back(argument.data());
    }
    argv.push_back(nullptr);

    pid_t pid = 0;
    const int status = posix_spawn(&pid, executable.c_str(), nullptr, nullptr, argv.data(), environ);
    if (status != 0) {
        throw std::runtime_error("posix_spawn of velodyne_node failed: " + std::to_string(status));
    }
    return pid;
}

/// Stops the node with SIGINT, as Ctrl-C does, and returns its exit status. The node is killed
/// when it has not exited after 10 s.
int stopNode(pid_t pid)
{
    kill(pid, SIGINT);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    int        status = 0;
    while (waitpid(pid, &status, WNOHANG) != pid) {
        if (std::chrono::steady_clock::now() > deadline) {
            kill(pid, SIGKILL);
            waitpid(pid, &status, 0);
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

}  // namespace

// The hztests of the upstream node: the scan rate and the diagnostics rate after the wait, within
// the tolerance.
TEST(VelodyneNodeHertz, ScanRateIsTenHertz)
{
    const std::filesystem::path capture = std::filesystem::absolute("synthetic_" + gModel + ".pcap");
    writeCapture(capture);
    setenv("VELODYNE_TEST_MODEL", gModel.c_str(), 1);
    setenv("VELODYNE_TEST_PCAP", capture.c_str(), 1);

    hypha::testing::Bus node("velodyne_hz_test");
    ScanCounter counter;
    const hypha::testing::Subscriber<velodyne_msgs::VelodyneScan> subscriber =
        node.subscribe<velodyne_msgs::VelodyneScan>(
            hypha::Topic{"/velodyne_packets"}, hypha::bind<&ScanCounter::onScan>(counter)
        );
    DiagnosticsCounter diagnostics;
    const hypha::testing::Subscriber<diagnostic_msgs::DiagnosticArray> diagnosticsSubscriber =
        node.subscribe<diagnostic_msgs::DiagnosticArray>(
            hypha::Topic{"/diagnostics"}, hypha::bind<&DiagnosticsCounter::onArray>(diagnostics)
        );

    const pid_t pid = startNode(VELODYNE_TEST_CONFIG);
    EXPECT_TRUE(node.runFor(hypha::Duration::fromSeconds(kWaitTime)).ok());
    counter.reset();
    diagnostics.reset();
    EXPECT_TRUE(node.runFor(hypha::Duration::fromSeconds(kTestDuration)).ok());
    const std::size_t scans = counter.count();
    const std::size_t arrays = diagnostics.arrays();
    const int exitStatus = stopNode(pid);

    const double hz = static_cast<double>(scans) / kTestDuration;
    EXPECT_GE(hz, kHz - kHzError) << gModel << ": " << scans << " scans in " << kTestDuration << " s";
    EXPECT_LE(hz, kHz + kHzError) << gModel << ": " << scans << " scans in " << kTestDuration << " s";
    const double diagnosticsHz = static_cast<double>(arrays) / kTestDuration;
    EXPECT_GE(diagnosticsHz, kDiagnosticsHz - kDiagnosticsHzError) << gModel << ": " << arrays << " arrays in " << kTestDuration << " s";
    EXPECT_LE(diagnosticsHz, kDiagnosticsHz + kDiagnosticsHzError) << gModel << ": " << arrays << " arrays in " << kTestDuration << " s";
    EXPECT_EQ(diagnostics.withTopic(), arrays) << "each array has the status of velodyne_packets";
    EXPECT_EQ(exitStatus, 0) << "velodyne_node did not stop cleanly";
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    if (argc != 2) {
        std::cerr << "usage: velodyne_node_hertz_test <model>\n";
        return 2;
    }
    gModel = argv[1];
    return RUN_ALL_TESTS();
}
