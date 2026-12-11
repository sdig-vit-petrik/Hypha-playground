// A simulated Livox HAP, for the tests of the driver node. It speaks the HAP's UDP protocol as the
// "Livox HAP SDK Communication Protocol" (the wiki of Livox-SDK2, Livox-SDK-Communication-Protocol-
// HAP(English).md, cited below as "wiki") describes it, and nothing else:
//
//   discovery   a broadcast to port 56000 (wiki 4.1, cmd 0x0000) is answered with the device
//               type, serial number, address and command port of the lidar;
//   commands    0x0100 (set) is acknowledged key by key and applied: the data type, the pattern,
//               the blind spot, the attitude, the destinations of points and IMU, the work mode,
//               the IMU switch (wiki 4.2); 0x0101 (get) is answered for the firmware type;
//   streaming   once the work mode is SAMPLING and the start delay (the motor starting up) has
//               passed, packets of 96 points (wiki 2.1, 2.3) go from port 57000 to the host at
//               the pace given, and IMU packets of one sample from port 58000 at 200 Hz.
//
// The values are formulas of the index of the point or the sample (stream_formulas.h), which
// the tests compute again. The simulator does not model what the driver does not use: the logs,
// the upgrade, the pushed status, the fault codes, a second lidar.
//
//   livox_hap_simulator --lidar-ip=127.0.0.1 --packets=2000 --pace-ns=212400 --time-type=1
//                       --summary=out.txt --send-times=times.bin
//
// It runs until SIGTERM or SIGINT and writes its summary then.

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "stream_formulas.h"

namespace {

using namespace livox_hap::stream;

// The protocol, as the wiki states it.
constexpr uint16_t kCmdPort = 56000;    // wiki 1.3: the lidar's command port, and discovery
constexpr uint16_t kPointPort = 57000;  // wiki 1.3: point cloud, from the lidar
constexpr uint16_t kImuPort = 58000;    // wiki 1.3: IMU, from the lidar
constexpr uint8_t  kDeviceTypeHap = 10; // wiki 4.5, dev_type of 0x0400: "10: HAP"
constexpr int      kDataHeaderBytes = 36;  // wiki 2.1: the data starts at offset 36
constexpr int      kFrameHeaderBytes = 24; // wiki 3.1: the data of a command starts at offset 24

// Wiki 3.2 and 4: the commands, and the keys of 0x0100.
constexpr uint16_t kCmdDiscovery = 0x0000;
constexpr uint16_t kCmdSet = 0x0100;
constexpr uint16_t kCmdGet = 0x0101;
constexpr uint16_t kKeyPclDataType = 0x0000;
constexpr uint16_t kKeyPatternMode = 0x0001;
constexpr uint16_t kKeyPointHost = 0x0006;
constexpr uint16_t kKeyImuHost = 0x0007;
constexpr uint16_t kKeyAttitude = 0x0012;
constexpr uint16_t kKeyBlindSpot = 0x0013;
constexpr uint16_t kKeyWorkMode = 0x001A;
constexpr uint16_t kKeyImuEnable = 0x001C;
constexpr uint16_t kKeyFirmwareType = 0x8010;

// Wiki 6, CRC Algorithm: CRC-16/CCITT-FALSE and CRC-32 (reflected, init and xor 0xFFFFFFFF).
uint16_t crc16(const uint8_t* data, size_t size)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < size; ++i) {
        crc ^= static_cast<uint16_t>(data[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

uint32_t crc32(const uint8_t* data, size_t size)
{
    static const std::vector<uint32_t> table = [] {
        std::vector<uint32_t> entries(256);
        for (uint32_t index = 0; index < 256; ++index) {
            uint32_t value = index;
            for (int bit = 0; bit < 8; ++bit) {
                value = (value & 1U) ? (value >> 1) ^ 0xEDB88320U : value >> 1;
            }
            entries[index] = value;
        }
        return entries;
    }();
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < size; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFU;
}

template <typename T>
void put(std::vector<uint8_t>& buffer, size_t offset, T value)
{
    std::memcpy(buffer.data() + offset, &value, sizeof(T));
}

template <typename T>
T get(const uint8_t* data, size_t offset)
{
    T value;
    std::memcpy(&value, data + offset, sizeof(T));
    return value;
}

int64_t nowNs(clockid_t clock)
{
    timespec time{};
    clock_gettime(clock, &time);
    return static_cast<int64_t>(time.tv_sec) * 1'000'000'000 + time.tv_nsec;
}

std::atomic<bool> gStop{false};

void onSignal(int)
{
    gStop = true;
}

struct Options
{
    std::string lidarIp = "127.0.0.1";
    uint64_t    packets = 0;          // 0: until stopped
    int64_t     paceNs = kPacketNs;   // between two packets: 96 points at 452 kHz (wiki 2.3)
    int64_t     packetNs = kPacketNs; // the time the 96 points of a packet span in the stamps
    int         timeType = 1;         // wiki 2.2: 0 no sync, 1 gPTP
    int         startDelayMs = 500;   // the motor starting up (wiki 1.2, MOTORSTARUP)
    bool        imu = true;
    int         dropAcks = 0;         // the first acknowledgements of the settings that are not sent
    std::string summary;
    std::string sendTimes;
};

class Simulator
{
  public:
    explicit Simulator(Options options) : options_(std::move(options))
    {
        lidarAddress_ = address(options_.lidarIp, 0);
        commandSocket_ = makeSocket(options_.lidarIp, kCmdPort, false);
        discoverySocket_ = makeSocket("0.0.0.0", kCmdPort, true);
        pointSocket_ = makeSocket(options_.lidarIp, kPointPort, false);
        imuSocket_ = makeSocket(options_.lidarIp, kImuPort, false);
    }

    int run()
    {
        std::thread stream(&Simulator::stream, this);
        pollfd sockets[2] = {{commandSocket_, POLLIN, 0}, {discoverySocket_, POLLIN, 0}};
        while (!gStop) {
            if (poll(sockets, 2, 50) <= 0) {
                continue;
            }
            for (pollfd& socket : sockets) {
                if (socket.revents & POLLIN) {
                    handle(socket.fd);
                }
            }
        }
        stop_ = true;
        stream.join();
        writeSummary();
        return 0;
    }

  private:
    static sockaddr_in address(const std::string& ip, uint16_t port)
    {
        sockaddr_in result{};
        result.sin_family = AF_INET;
        result.sin_port = htons(port);
        inet_pton(AF_INET, ip.c_str(), &result.sin_addr);
        return result;
    }

    static int makeSocket(const std::string& ip, uint16_t port, bool broadcast)
    {
        const int socketFd = socket(AF_INET, SOCK_DGRAM, 0);
        int       on = 1;
        setsockopt(socketFd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
#ifdef __APPLE__
        setsockopt(socketFd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));  // BSD: two sockets on one address and port
#endif
        if (broadcast) {
            setsockopt(socketFd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
        }
        const sockaddr_in local = address(ip, port);
        if (bind(socketFd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
            std::perror(("simulator: bind " + ip + ":" + std::to_string(port)).c_str());
            std::exit(1);
        }
        return socketFd;
    }

    // Wiki 3.1: a frame of the command protocol.
    std::vector<uint8_t> frame(uint32_t sequence, uint16_t command, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> bytes(kFrameHeaderBytes + data.size(), 0);
        bytes[0] = 0xAA;
        bytes[1] = 0;
        put<uint16_t>(bytes, 2, static_cast<uint16_t>(bytes.size()));
        put<uint32_t>(bytes, 4, sequence);
        put<uint16_t>(bytes, 8, command);
        bytes[10] = 1;  // ACK
        bytes[11] = 1;  // sent by the LiDAR
        put<uint16_t>(bytes, 18, crc16(bytes.data(), 18));
        put<uint32_t>(bytes, 20, data.empty() ? 0U : crc32(data.data(), data.size()));
        std::memcpy(bytes.data() + kFrameHeaderBytes, data.data(), data.size());
        return bytes;
    }

    void reply(const sockaddr_in& to, const std::vector<uint8_t>& bytes)
    {
        sendto(commandSocket_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));
    }

    void handle(int socketFd)
    {
        uint8_t     buffer[2048];
        sockaddr_in from{};
        socklen_t   fromSize = sizeof(from);
        const ssize_t size = recvfrom(socketFd, buffer, sizeof(buffer), 0, reinterpret_cast<sockaddr*>(&from), &fromSize);
        if (size < kFrameHeaderBytes || buffer[0] != 0xAA || buffer[10] != 0) {
            return;  // not a request of a command frame
        }
        const uint8_t* data = buffer + kFrameHeaderBytes;
        const size_t   dataSize = static_cast<size_t>(size) - kFrameHeaderBytes;
        const bool     valid = get<uint16_t>(buffer, 18) == crc16(buffer, 18)
                            && get<uint32_t>(buffer, 20) == (dataSize == 0 ? 0U : crc32(data, dataSize));
        if (!valid) {
            ++badFrames_;
            return;
        }
        const uint32_t sequence = get<uint32_t>(buffer, 4);
        const uint16_t command = get<uint16_t>(buffer, 8);
        std::lock_guard<std::mutex> lock(mutex_);
        if (command == kCmdDiscovery) {
            ++discoveries_;
            reply(from, frame(sequence, command, discoveryAck()));
        } else if (command == kCmdSet) {
            commander_ = from.sin_addr;
            set(sequence, data, dataSize, from);
        } else if (command == kCmdGet) {
            reply(from, frame(sequence, command, getAck(data, dataSize)));
        }
    }

    // Wiki 4.1: ret_code, dev_type, serial_number[16], lidar_ip[4], cmd_port.
    std::vector<uint8_t> discoveryAck()
    {
        std::vector<uint8_t> data(24, 0);
        data[1] = kDeviceTypeHap;
        std::memcpy(data.data() + 2, "HAPSIM000000001", 15);  // 15 characters, as a Livox serial number is
        std::memcpy(data.data() + 18, &lidarAddress_.sin_addr, 4);
        put<uint16_t>(data, 22, kCmdPort);
        return data;
    }

    // Wiki 4.2, 0x0100: key_num, rsvd, then the key_value_list: key, length, value.
    void set(uint32_t sequence, const uint8_t* data, size_t size, const sockaddr_in& from)
    {
        const uint16_t keys = get<uint16_t>(data, 0);
        size_t         offset = 4;
        for (uint16_t index = 0; index < keys && offset + 4 <= size; ++index) {
            const uint16_t key = get<uint16_t>(data, offset);
            const uint16_t length = get<uint16_t>(data, offset + 2);
            apply(key, data + offset + 4, length);
            offset += 4 + length;
        }
        // The configuration of the destinations, 0x0006, is repeated by the SDK itself; the
        // acknowledgements dropped are those of the settings of the driver.
        const bool destinations = keys > 0 && get<uint16_t>(data, 4) == kKeyPointHost;
        if (!destinations && acksDropped_ < options_.dropAcks) {
            ++acksDropped_;
            return;
        }
        std::vector<uint8_t> ack(3, 0);  // ret_code 0 (LVX_RET_SUCCESS), error_key 0
        reply(from, frame(sequence, kCmdSet, ack));
    }

    void apply(uint16_t key, const uint8_t* value, uint16_t length)
    {
        setLog_ += "key 0x" + hex(key) + " =";
        for (uint16_t index = 0; index < length; ++index) {
            setLog_ += " " + std::to_string(value[index]);
        }
        setLog_ += "\n";
        if (key == kKeyPclDataType && length == 1) {
            dataType_ = value[0];
        } else if (key == kKeyPointHost && length == 8) {
            pointHost_ = destinationOf(value);
        } else if (key == kKeyImuHost && length == 8) {
            imuHost_ = destinationOf(value);
        } else if (key == kKeyWorkMode && length == 1 && value[0] == 1) {
            workStartedAt_ = nowNs(CLOCK_MONOTONIC);
        } else if (key == kKeyImuEnable && length == 1) {
            imuEnabled_ = value[0] != 0;
        }
    }

    // Wiki 4.2, 0x0006: data[0-3] destination address, data[4-5] destination port.
    static sockaddr_in destinationOf(const uint8_t* value)
    {
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        std::memcpy(&destination.sin_addr, value, 4);
        destination.sin_port = htons(get<uint16_t>(value, 4));
        return destination;
    }

    // Wiki 4.2, 0x0101: ret_code, key_num, key_value_list. Only the firmware type is a value.
    std::vector<uint8_t> getAck(const uint8_t* data, size_t size)
    {
        std::vector<uint8_t> ack(3, 0);
        const uint16_t keys = size >= 4 ? get<uint16_t>(data, 0) : 0;
        put<uint16_t>(ack, 1, keys);
        for (uint16_t index = 0; index < keys && 4 + 2 * (index + 1U) <= size; ++index) {
            const uint16_t key = get<uint16_t>(data, 4 + 2 * index);
            std::vector<uint8_t> entry(4, 0);
            put<uint16_t>(entry, 0, key);
            if (key == kKeyFirmwareType) {
                put<uint16_t>(entry, 2, 1);
                entry.push_back(1);  // wiki 4.2: 1 is app1, not the loader
            }
            ack.insert(ack.end(), entry.begin(), entry.end());
        }
        return ack;
    }

    static std::string hex(uint16_t value)
    {
        char text[8];
        std::snprintf(text, sizeof(text), "%04X", value);
        return text;
    }

    bool streaming()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return workStartedAt_ != 0 && nowNs(CLOCK_MONOTONIC) - workStartedAt_ >= options_.startDelayMs * 1'000'000LL;
    }

    // The point packets, one every paceNs, and the IMU samples between them by the time of their stamps.
    void stream()
    {
        while (!stop_ && !streaming()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        sockaddr_in      pointTo{};
        sockaddr_in      imuTo{};
        uint8_t          dataType = 1;
        bool             imuEnabled = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pointTo = pointHost_.sin_family != 0 ? pointHost_ : defaultHost(kPointPort);
            imuTo = imuHost_.sin_family != 0 ? imuHost_ : defaultHost(kImuPort);
            dataType = dataType_;
            imuEnabled = imuEnabled_;
        }
        std::chrono::steady_clock::time_point next = std::chrono::steady_clock::now();
        uint64_t imuIndex = 0;
        for (uint64_t packet = 0; !stop_ && (options_.packets == 0 || packet < options_.packets); ++packet) {
            const int64_t stampNs = kStartNs + static_cast<int64_t>(packet) * options_.packetNs;
            while (options_.imu && imuEnabled && kStartNs + static_cast<int64_t>(imuIndex) * kImuPeriodNs <= stampNs) {
                sendImu(imuTo, imuIndex++);
            }
            sendPoints(pointTo, packet, dataType);
            if (options_.paceNs > 0) {
                next += std::chrono::nanoseconds(options_.paceNs);
                std::this_thread::sleep_until(next);
            }
        }
        while (!stop_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    // Wiki 1.3, "Destination IP address automatically setting algorithm": the sender of the commands.
    sockaddr_in defaultHost(uint16_t port)
    {
        sockaddr_in host{};
        host.sin_family = AF_INET;
        host.sin_addr = commander_;
        host.sin_port = htons(port);
        return host;
    }

    // Wiki 2.1: the header of a packet of points or IMU data.
    std::vector<uint8_t> dataPacket(uint16_t dots, uint16_t counter, uint8_t dataType, int64_t stampNs, size_t pointBytes)
    {
        std::vector<uint8_t> bytes(kDataHeaderBytes + dots * pointBytes, 0);
        bytes[0] = 0;
        put<uint16_t>(bytes, 1, static_cast<uint16_t>(bytes.size()));
        put<uint16_t>(bytes, 3, dataType == 0 ? 0 : static_cast<uint16_t>(options_.packetNs / 100));
        put<uint16_t>(bytes, 5, dots);
        put<uint16_t>(bytes, 7, counter);
        bytes[9] = 0;
        bytes[10] = dataType;
        bytes[11] = static_cast<uint8_t>(options_.timeType);
        put<uint64_t>(bytes, 28, static_cast<uint64_t>(options_.timeType == 0 ? nowNs(CLOCK_MONOTONIC) : stampNs));
        return bytes;
    }

    void sendPoints(const sockaddr_in& to, uint64_t packet, uint8_t dataType)
    {
        const size_t         pointBytes = dataType == 1 ? 14 : 8;  // wiki 2.3
        const int64_t        stampNs = kStartNs + static_cast<int64_t>(packet) * options_.packetNs;
        std::vector<uint8_t> bytes = dataPacket(kPointsPerPacket, static_cast<uint16_t>(packet), dataType, stampNs, pointBytes);
        for (int dot = 0; dot < kPointsPerPacket; ++dot) {
            const PointMm point = pointOf(packet * kPointsPerPacket + static_cast<uint64_t>(dot));
            const size_t  at = kDataHeaderBytes + static_cast<size_t>(dot) * pointBytes;
            if (dataType == 1) {
                put<int32_t>(bytes, at, point.x);
                put<int32_t>(bytes, at + 4, point.y);
                put<int32_t>(bytes, at + 8, point.z);
                bytes[at + 12] = point.reflectivity;
                bytes[at + 13] = point.tag;
            } else {
                put<int16_t>(bytes, at, static_cast<int16_t>(point.x / 10));
                put<int16_t>(bytes, at + 2, static_cast<int16_t>(point.y / 10));
                put<int16_t>(bytes, at + 4, static_cast<int16_t>(point.z / 10));
                bytes[at + 6] = point.reflectivity;
                bytes[at + 7] = point.tag;
            }
        }
        put<uint32_t>(bytes, 24, crc32(bytes.data() + 28, bytes.size() - 28));
        if (!options_.sendTimes.empty()) {
            sendTimes_.push_back(nowNs(CLOCK_REALTIME));
        }
        sendto(pointSocket_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));
        ++packetsSent_;
    }

    void sendImu(const sockaddr_in& to, uint64_t index)
    {
        const int64_t        stampNs = kStartNs + static_cast<int64_t>(index) * kImuPeriodNs;
        std::vector<uint8_t> bytes = dataPacket(1, static_cast<uint16_t>(index), 0, stampNs, 24);
        const ImuSample      sample = imuOf(index);
        std::memcpy(bytes.data() + kDataHeaderBytes, sample.gyro, 12);
        std::memcpy(bytes.data() + kDataHeaderBytes + 12, sample.acc, 12);
        put<uint32_t>(bytes, 24, crc32(bytes.data() + 28, bytes.size() - 28));
        sendto(imuSocket_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));
        ++imuSent_;
    }

    void writeSummary()
    {
        if (!options_.summary.empty()) {
            std::ofstream out(options_.summary);
            out << "discoveries=" << discoveries_ << "\n"
                << "bad_frames=" << badFrames_ << "\n"
                << "acks_dropped=" << acksDropped_ << "\n"
                << "packets_sent=" << packetsSent_ << "\n"
                << "points_sent=" << packetsSent_ * kPointsPerPacket << "\n"
                << "imu_sent=" << imuSent_ << "\n"
                << "data_type=" << static_cast<int>(dataType_) << "\n"
                << "imu_enabled=" << imuEnabled_ << "\n"
                << "set_commands:\n" << setLog_;
        }
        if (!options_.sendTimes.empty()) {
            std::ofstream out(options_.sendTimes, std::ios::binary);
            out.write(reinterpret_cast<const char*>(sendTimes_.data()), static_cast<std::streamsize>(sendTimes_.size() * sizeof(int64_t)));
        }
    }

    Options                  options_;
    sockaddr_in              lidarAddress_{};
    int                      commandSocket_ = -1;
    int                      discoverySocket_ = -1;
    int                      pointSocket_ = -1;
    int                      imuSocket_ = -1;
    std::mutex               mutex_;
    std::atomic<bool>        stop_{false};
    // Under mutex_: what the commands set.
    in_addr                  commander_{};
    sockaddr_in              pointHost_{};
    sockaddr_in              imuHost_{};
    uint8_t                  dataType_ = 1;  // wiki 4.2: the default value 0x01
    bool                     imuEnabled_ = true;  // wiki 4.2: the default of a HAP Tx
    int64_t                  workStartedAt_ = 0;
    std::string              setLog_;
    int                      discoveries_ = 0;
    int                      acksDropped_ = 0;
    std::atomic<int>         badFrames_{0};
    std::atomic<uint64_t>    packetsSent_{0};
    std::atomic<uint64_t>    imuSent_{0};
    std::vector<int64_t>     sendTimes_;
};

Options parse(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const size_t      equals = argument.find('=');
        const std::string name = argument.substr(0, equals);
        const std::string value = equals == std::string::npos ? "" : argument.substr(equals + 1);
        if (name == "--lidar-ip") {
            options.lidarIp = value;
        } else if (name == "--packets") {
            options.packets = std::stoull(value);
        } else if (name == "--pace-ns") {
            options.paceNs = std::stoll(value);
        } else if (name == "--packet-ns") {
            options.packetNs = std::stoll(value);
        } else if (name == "--time-type") {
            options.timeType = std::stoi(value);
        } else if (name == "--start-delay-ms") {
            options.startDelayMs = std::stoi(value);
        } else if (name == "--imu") {
            options.imu = value != "0";
        } else if (name == "--drop-acks") {
            options.dropAcks = std::stoi(value);
        } else if (name == "--summary") {
            options.summary = value;
        } else if (name == "--send-times") {
            options.sendTimes = value;
        } else {
            std::fprintf(stderr, "simulator: unknown option %s\n", argument.c_str());
            std::exit(2);
        }
    }
    return options;
}

}  // namespace

int main(int argc, char** argv)
{
    signal(SIGTERM, onSignal);
    signal(SIGINT, onSignal);
    return Simulator(parse(argc, argv)).run();
}
