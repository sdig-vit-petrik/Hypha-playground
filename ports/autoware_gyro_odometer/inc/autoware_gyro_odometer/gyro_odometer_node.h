#pragma once

/// @file
/// GyroOdometerNode: the gyro odometer of Autoware (autoware_gyro_odometer) as a cycle. It fuses the twist of the
/// vehicle (linear velocity) with the angular velocity of an IMU: the IMU is brought into `output_frame`, and
/// whenever both inputs have fresh samples the upstream core sends the fused twist, with and without covariance,
/// as it was and with the angular velocity zeroed when the vehicle stands.
/// - vehicle_twist_with_covariance, imu: Arrivals, both triggers. Samples are read in the order of their stamps
///   (upstream read them in the order the callbacks ran).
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
    Arrivals<geometry_msgs::TwistWithCovarianceStamped> vehicle_twist{*this, "vehicle_twist_with_covariance", perStep(10)};
    Arrivals<sensor_msgs::Imu>                          imu{*this, "imu", perStep(10)};
    hypha::Transforms                                   transforms{*this};

    Output<geometry_msgs::TwistStamped>               twist_raw{*this, "twist_raw"};
    Output<geometry_msgs::TwistWithCovarianceStamped> twist_with_covariance_raw{*this, "twist_with_covariance_raw"};
    Output<geometry_msgs::TwistStamped>               twist{*this, "twist"};
    Output<geometry_msgs::TwistWithCovarianceStamped> twist_with_covariance{*this, "twist_with_covariance"};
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
