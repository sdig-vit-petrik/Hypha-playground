#pragma once

/// @file
/// SoakSimulator: the sensors of a vehicle that drives round a closed road for ever, as one cycle on the clock of the host. It stands in for a
/// recorded drive in a soak test of the localization and the lidar perception of the stack, and it knows the truth, so the test can check what the
/// stack says and not only that it says something.
///
/// Each step computes where everything is from the time since the first step (Route, Scene) and the noise from that time and the seed (Noise).
/// Nothing is integrated or remembered from one step to the next but which cloud was the last, so nothing drifts or grows in a week, a late step
/// loses its own samples and no more, and the same steps give the same messages. The time is the one of the stamps, so when the clock of the host
/// is set the vehicle is where the stamps say it is.
///
/// Every step, the rate of the GNSS/INS receiver and the IMU (`rates.navigation_hz`):
///   out  autoware_orientation   the orientation of the GNSS/INS in the map
///   out  fix                    the fix of the antenna, which `gnss` puts beside base_link: the inverse of the projection of the GNSS poser
///   out  twist                  the speed of the INS, in base_link
///   out  imu                    in base_link
///   out  truth_odometry         base_link in the map, with no noise. It stands on the ground: on a slope it has a height, a pitch and a roll, and
///                               so have the messages above
/// The steps nearest to `rates.lidar_hz`, both of the instant `lidar.delay_ms` before the step, which is their stamp: a cloud is sent after the turn
/// that made it, and the stack counts on that (it looks up the pose at the stamp of the cloud, which the localization must have sent by then):
///   out  cloud                  the lidar, in base_link, as PointXYZIRC
///   out  truth_objects          the things that have `lidar.visible_points` points or more in that cloud, in the map: the vehicles and the people
///                               with their class, what stands there as UNKNOWN, which the monitor takes for what may be tracked and need not be.
///                               The id of a thing is always the same.
/// Once, latched:
///   out  tf_static              base_link to the antenna, the one static transform the stack looks up

#include "soak_simulator/lidar.h"
#include "soak_simulator/scene.h"

#include <hypha/hypha.h>

#include <GeographicLib/LocalCartesian.hpp>

#include <autoware_perception_msgs/TrackedObjects.h>
#include <autoware_sensing_msgs/GnssInsOrientationStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_msgs/TFMessage.h>

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace soak_simulator {

class SoakSimulator final : public hypha::CycleNode
{
    // Before the outputs, whose memory they are the measure of.
    Scene scene_;
    Lidar lidar_;

  public:
    /// Reads the parameter file. @throws hypha::ConfigError for a value that is missing or that makes no road, no lidar or no rate.
    SoakSimulator();

    Output<autoware_sensing_msgs::GnssInsOrientationStamped> autoware_orientation{*this, "autoware_orientation"};
    Output<sensor_msgs::NavSatFix>                           fix{*this, "fix"};
    Output<geometry_msgs::TwistWithCovarianceStamped>        twist{*this, "twist"};
    Output<sensor_msgs::Imu>                                 imu{*this, "imu"};
    Output<nav_msgs::Odometry>                               truth_odometry{*this, "truth_odometry"};
    Output<sensor_msgs::PointCloud2>                         cloud{*this, "cloud", maxPayloadDynamic(cloudBound())};
    Output<autoware_perception_msgs::TrackedObjects>         truth_objects{*this, "truth_objects", maxPayloadDynamic(objectsBound())};
    Output<tf2_msgs::TFMessage>                              tf_static{*this, "tf_static", latched, maxPayloadDynamic(4096)};

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    const Scene& scene() const { return scene_; }

  private:
    /// The deviations of the noise, which are also the covariances of the messages.
    struct Deviations
    {
        double position, orientation;                                          // of the GNSS/INS [m], [rad]
        double speed, turn;                                                    // of the twist [m/s], [rad/s]
        double imu_orientation, imu_angular_velocity, imu_linear_acceleration; // [rad], [rad/s], [m/s^2]
    };

    /// Everything of a cloud but its size and its points.
    static sensor_msgs::PointCloud2 cloudHead();
    /// The largest cloud and the largest set of objects of the scene, in bytes.
    uint64_t cloudBound() const;
    uint64_t objectsBound() const;
    static Deviations readDeviations();

    void sendStatic(const hypha::CycleTime& time);
    void sendNavigation(const hypha::CycleTime& time, int64_t elapsed_ns);
    void sendCloud(const hypha::CycleTime& time, int64_t elapsed_ns);

    std::string                   map_frame_, base_frame_, gnss_frame_;
    int64_t                       step_ns_, cloud_ns_;
    hypha::Duration               cloud_delay_;
    uint64_t                      seed_;
    Deviations                    deviations_;
    std::array<double, 3>         antenna_;  // in base_link [m]
    GeographicLib::LocalCartesian projection_;
    uint32_t                      visible_points_;
    sensor_msgs::PointCloud2      cloud_head_;

    std::optional<hypha::Time>    start_;       // of the first step
    std::optional<int64_t>        last_cloud_;  // its number
    // of the last cloud, kept for their memory: the boxes in base_link, the thing of each and the points on each, and the points on each thing
    std::vector<Box>              boxes_;
    std::vector<size_t>           owners_;
    std::vector<uint32_t>         hits_, thing_hits_;
};

}  // namespace soak_simulator
