#pragma once

/// @file
/// SoakSimulator: the GNSS/INS and the IMU of a vehicle that drives round a closed road for ever, as one cycle on the clock of the host, and the truth
/// of its pose. With SoakLidar and SoakCameras, which see the same World from processes of their own, it stands in for a recorded drive in a soak
/// test of the stack, and it knows the truth, so the test can check what the stack says and not only that it says something.
///
/// Each step computes where everything is from the time of the clock (World) and the noise from that time and the seed (Noise). Nothing is integrated
/// or remembered from one step to the next, so nothing drifts or grows in a week, a late step loses its own samples and no more, and the same steps
/// give the same messages. The time is the one of the stamps, so when the clock of the host is set the vehicle is where the stamps say it is.
///
/// Every step, at `rate_hz`:
///   out  autoware_orientation   the orientation of the GNSS/INS in the map
///   out  fix                    the fix of the antenna, which `gnss` puts beside base_link: the inverse of the projection of the GNSS poser
///   out  twist                  the speed of the INS, in base_link
///   out  imu                    in base_link
///   out  truth_odometry         base_link in the map, with no noise. It stands on the ground: on a slope it has a height, a pitch and a roll, and
///                               so have the messages above
/// Once, latched:
///   out  tf_static              base_link to the antenna

#include "soak_simulator/world.h"

#include <hypha/hypha.h>

#include <GeographicLib/LocalCartesian.hpp>

#include <autoware_sensing_msgs/GnssInsOrientationStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_msgs/TFMessage.h>

#include <array>
#include <cstdint>
#include <string>

namespace soak_simulator {

class SoakSimulator final : public hypha::CycleNode
{
  public:
    /// Reads the parameter file. @throws hypha::ConfigError for a value that is missing or that makes no road or no rate.
    SoakSimulator();

    Output<autoware_sensing_msgs::GnssInsOrientationStamped> autoware_orientation{*this, "autoware_orientation"};
    Output<sensor_msgs::NavSatFix>                           fix{*this, "fix"};
    Output<geometry_msgs::TwistWithCovarianceStamped>        twist{*this, "twist"};
    Output<sensor_msgs::Imu>                                 imu{*this, "imu"};
    Output<nav_msgs::Odometry>                               truth_odometry{*this, "truth_odometry"};
    Output<tf2_msgs::TFMessage>                              tf_static{*this, "tf_static", latched, maxPayloadDynamic(4096)};

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    const Scene& scene() const { return world_.scene; }

  private:
    /// The deviations of the noise, which are also the covariances of the messages.
    struct Deviations
    {
        double position, orientation;                                          // of the GNSS/INS [m], [rad]
        double speed, turn;                                                    // of the twist [m/s], [rad/s]
        double imu_orientation, imu_angular_velocity, imu_linear_acceleration; // [rad], [rad/s], [m/s^2]
    };

    static Deviations readDeviations();

    World                         world_;
    std::string                   gnss_frame_;
    int64_t                       step_ns_;
    Deviations                    deviations_;
    std::array<double, 3>         antenna_;  // in base_link [m]
    GeographicLib::LocalCartesian projection_;
    bool                          announced_{false};  // the static transform is sent
};

}  // namespace soak_simulator
