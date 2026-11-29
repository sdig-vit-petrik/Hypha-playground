#pragma once

/// @file
/// GyroOdometerNode: the gyro odometer of Autoware (autoware_gyro_odometer) as a cycle. It fuses the twist of the
/// vehicle (linear velocity) with the angular velocity of an IMU: the IMU is brought into `output_frame`, and
/// whenever both inputs have fresh samples the upstream core sends the fused twist, with and without covariance,
/// as it was and with the angular velocity zeroed when the vehicle stands.
/// - imu: Arrivals, the trigger. vehicle_twist_with_covariance: Arrivals, read in each step. Samples are read in the order of their
///   stamps (upstream read them in the order the callbacks ran); a twist waits for the next IMU sample, 10 ms at 100 Hz.
/// - twist_raw, twist_with_covariance_raw, twist, twist_with_covariance: the fused twist.
/// - diagnostics: the status of the node, 10 times a second (upstream's 100 ms timer).
/// - transforms: the transform of the IMU frame is looked up in each step that has an IMU sample.

#include <hypha/cycle_timer.h>
#include <hypha/cycle_transforms.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <sensor_msgs/Imu.h>

#include "gyro_odometer.hpp"
#include "gyro_odometer_diagnostics.hpp"

#include <optional>
#include <string>

namespace autoware_gyro_odometer {

class GyroOdometerNode final : public hypha::CycleNode
{
  public:
    Arrivals<geometry_msgs::TwistWithCovarianceStamped> vehicle_twist{*this, "vehicle_twist_with_covariance", perStep(16)};
    Arrivals<sensor_msgs::Imu>                          imu{*this, "imu", perStep(16)};
    // The dynamic transforms come from `tf_topic` (default /tf). A system whose lookups are static or of one frame names a topic that
    // nobody sends: a node that reads /tf and sends /tf waits for its own report in a lockstep replay, and one that steps rarely cannot
    // drain it (the crop box's UPSTREAM.md).
    hypha::Transforms transforms{
        *this, hypha::Duration::fromNanos(static_cast<int64_t>(HYPHA_DEFAULT_TF_CACHE_NANOS)),
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    // a sample of the twist or of the imu may each give a fused twist: 16 and 16 of a step
    Output<geometry_msgs::TwistStamped>               twist_raw{*this, "twist_raw", perStep(32)};
    Output<geometry_msgs::TwistWithCovarianceStamped> twist_with_covariance_raw{*this, "twist_with_covariance_raw", perStep(32)};
    Output<geometry_msgs::TwistStamped>               twist{*this, "twist", perStep(32)};
    Output<geometry_msgs::TwistWithCovarianceStamped> twist_with_covariance{*this, "twist_with_covariance", perStep(32)};
    Output<diagnostic_msgs::DiagnosticArray>          diagnostics{*this, "diagnostics"};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    GyroOdometerNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    bool imuTransformed() const
    {
        return is_succeed_transform_imu_;
    }

  private:
    void publishData(const autoware::gyro_odometer::GyroOdometer::OutputData& data);
    void statusDiagnostics(hypha::DiagnosticStatusWrapper& status);

    std::string                           output_frame_;
    double                                message_timeout_sec_;
    autoware::gyro_odometer::GyroOdometer gyro_odometer_;
    hypha::DiagnosticUpdater              diagnostic_updater_;
    bool                                  is_succeed_transform_imu_{false};
};

}  // namespace autoware_gyro_odometer
