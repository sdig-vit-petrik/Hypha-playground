#pragma once

// The values of the stream of the simulated HAP (lidar_simulator.cpp), as formulas of the index of
// the point or the sample. The tests compute the same formulas to check what the node publishes.

#include <cstdint>

namespace livox_hap::stream {

constexpr int64_t kStartNs = 1'700'000'000'000'000'000;  // the stamp of the first point: a multiple of 100 ms
constexpr int     kPointsPerPacket = 96;                 // wiki 2.3, N
constexpr int64_t kPacketNs = 212'400;                   // 96 points at 452 kHz (wiki 2.3), as stamps
constexpr int64_t kImuPeriodNs = 5'000'000;              // 200 Hz

// A point in millimeters, as the lidar sends it (the data type 1; the data type 2 sends centimeters).
struct PointMm
{
    int32_t x, y, z;
    uint8_t reflectivity, tag;
};

inline PointMm pointOf(uint64_t index)
{
    return PointMm{
        static_cast<int32_t>(1000 + (index * 37) % 20000),
        static_cast<int32_t>(-5000 + static_cast<int64_t>((index * 53) % 10000)),
        static_cast<int32_t>(-1000 + static_cast<int64_t>((index * 29) % 2000)),
        static_cast<uint8_t>(index % 251), static_cast<uint8_t>(index % 7)};
}

struct ImuSample
{
    float gyro[3], acc[3];
};

inline ImuSample imuOf(uint64_t index)
{
    return ImuSample{
        {0.001F * static_cast<float>(index % 100), -0.002F * static_cast<float>(index % 50), 0.5F},
        {0.01F * static_cast<float>(index % 10), 0.0F, 1.0F + 0.001F * static_cast<float>(index % 7)}};
}

}  // namespace livox_hap::stream
