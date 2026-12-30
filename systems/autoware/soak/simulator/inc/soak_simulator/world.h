#pragma once

/// @file
/// World: what the processes of the simulator share. Each reads the same scene file and takes the time from the clock of the host, and where
/// everything is follows from these two alone. So the GNSS, the cloud and the pictures show one world, no message passes between the processes, and
/// one that starts later joins in the right place.

#include "soak_simulator/scene.h"

#include <hypha/hypha.h>

#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/TransformStamped.h>

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace soak_simulator {

struct World
{
    Scene       scene;
    uint32_t    seed;        ///< of the noise and of the ids of the objects
    double      range;       ///< [m], how far the sensors see
    int64_t     round_ns;    ///< after this time the scene repeats
    std::string map_frame;
    std::string base_frame;  ///< of the ego vehicle, on the ground
};

/// The world of the parameter file. @throws hypha::ConfigError for a value that is missing or that makes no road.
World readWorld();

/// The time that the places of the world are a function of: the clock of the host, whose zero is the beginning of a round.
inline int64_t worldTime(const hypha::CycleTime& time) { return time.now.nanos(); }

/// Tells a sensor that is slower than its node steps when it is due: at the step nearest to each multiple of its period on the clock of the host.
/// Two sensors in two processes whose periods fit are due together. After a late step there is one message and not all that were due.
class Beat
{
  public:
    /// @throws hypha::ConfigError when the sensor is due more often than the node steps.
    Beat(int64_t period_ns, int64_t step_ns);
    bool due(int64_t now_ns);
    /// The number of the last beat that was due, from the zero of the clock.
    int64_t number() const { return last_.value_or(0); }

  private:
    int64_t                period_ns_, step_ns_;
    std::optional<int64_t> last_;  // the number of the last beat
};

/// The steps of a node whose sensor has a Beat.
constexpr int64_t SENSOR_STEP_NS = 10'000'000;

/// The period [ns] of a rate in Hz, @p key of @p table.
int64_t periodOf(const hypha::ConfigView& table, const std::string& key);

/// @p make(), or a ConfigError with what the route, the scene or the sensor refused.
template <typename Make>
auto checked(Make&& make)
{
    try {
        return make();
    } catch (const std::invalid_argument& error) {
        throw hypha::ConfigError(std::string("soak_simulator: ") + error.what());
    }
}

geometry_msgs::Quaternion quaternion(double x, double y, double z, double w);
geometry_msgs::Quaternion product(const geometry_msgs::Quaternion& a, const geometry_msgs::Quaternion& b);
/// First the roll about x, then the pitch about y, then the yaw about z.
geometry_msgs::Quaternion attitudeOf(double yaw, double pitch = 0.0, double roll = 0.0);

/// The place of a sensor on the vehicle.
geometry_msgs::TransformStamped mountOf(const std::string& base, const std::string& sensor, const std::array<double, 3>& position,
                                        const geometry_msgs::Quaternion& rotation);

}  // namespace soak_simulator
