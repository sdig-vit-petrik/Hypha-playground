#pragma once

/// @file
/// Noise: the noise of a sensor as a pure function of the seed, the sensor, the time of the sample and a number within the sample. It keeps no
/// state, so a run repeats to the bit, a late step changes nothing after it, and the noise of day 7 costs what the noise of the first second does.

#include <cstdint>

namespace soak_simulator {

/// The finalizer of splitmix64: one 64-bit value to another, every bit of the input in every bit of the output.
constexpr uint64_t mix(uint64_t value)
{
    value += 0x9E3779B97F4A7C15ULL;
    value = (value ^ (value >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27U)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31U);
}

/// What the noise is for: two sensors of one step have noise of their own.
enum class Stream : uint64_t { FIX = 1, ORIENTATION, TWIST, IMU, LIDAR };

class Noise
{
  public:
    /// The largest value of normal(), either way: 2 sqrt(3).
    static constexpr double BOUND = 3.4641016151377544;

    constexpr Noise(uint64_t seed, Stream stream, int64_t elapsed_ns)
        : key_(mix(mix(mix(seed) ^ static_cast<uint64_t>(stream)) ^ static_cast<uint64_t>(elapsed_ns)))
    {
    }

    /// Number @p index of the sample: mean 0, variance 1, near normal and never beyond BOUND. It is the sum of four uniform numbers of 16 bits
    /// (the noise of a cloud is tens of thousands of these: a logarithm and a sine each would cost more than the ray cast).
    constexpr double normal(uint64_t index) const
    {
        const uint64_t bits = mix(key_ + index);
        const uint64_t sum = (bits & 0xFFFFU) + ((bits >> 16U) & 0xFFFFU) + ((bits >> 32U) & 0xFFFFU) + (bits >> 48U);
        // the sum of four has the mean 2 x 65535 and the variance 4 (65536^2 - 1) / 12
        return (static_cast<double>(sum) - 131070.0) * (1.7320508075688772 / 65536.0);
    }

  private:
    uint64_t key_;
};

}  // namespace soak_simulator
