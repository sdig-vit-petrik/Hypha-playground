#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("gyro_odometer")

#include "autoware_gyro_odometer/gyro_odometer_node.h"

#include <autoware_utils_geometry/msg/covariance.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace autoware_gyro_odometer {

namespace {

namespace constraints = hypha::constraints;
using autoware::gyro_odometer::GyroOdometer;

// upstream's transform_covariance (gyro_odometer_node.cpp): the largest of the three variances on the diagonal
std::array<double, 9> transformCovariance(const std::array<double, 9>& cov)
{
    using COV_IDX = autoware_utils_geometry::xyz_covariance_index::XYZ_COV_IDX;
    const double max_cov = std::max({cov[COV_IDX::X_X], cov[COV_IDX::Y_Y], cov[COV_IDX::Z_Z]});
    std::array<double, 9> out{};
    out.fill(0.);
    out[COV_IDX::X_X] = max_cov;
    out[COV_IDX::Y_Y] = max_cov;
    out[COV_IDX::Z_Z] = max_cov;
    return out;
}

int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000LL + static_cast<int64_t>(stamp.nsecs);
}

}  // namespace

GyroOdometerNode::GyroOdometerNode()
: output_frame_(hypha::config().required<std::string>("output_frame", constraints::nonempty())),
  message_timeout_sec_(hypha::config().required<double>("message_timeout_sec", constraints::positive())),
  gyro_odometer_(message_timeout_sec_),
  diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("gyro_odometer")))
{
    diagnostic_updater_.setHardwareID("gyro_odometer");
    diagnostic_updater_.setPeriod(0.1);
    diagnostic_updater_.add("status", this, &GyroOdometerNode::statusDiagnostics);
}

void GyroOdometerNode::setup(hypha::Node&)
{
    // One trigger: the IMU, the faster input; the twists of the vehicle that arrived are read in the same step, in the order of their
    // stamps. A second trigger of another publisher is a step of its own under simulated time, and the stamps of a cycle's
    // triggers must ascend across its ports (HYPHA_USE_SIM_TIME without the lockstep stops the node when they do not).
    this->setTrigger(this->imu);
}

void GyroOdometerNode::publishData(const GyroOdometer::OutputData& data)
{
    twist_raw.send(data.twist_raw);
    twist_with_covariance_raw.send(data.twist_with_covariance_raw);
    twist.send(data.twist);
    twist_with_covariance.send(data.twist_with_covariance);
}

hypha::State GyroOdometerNode::step(const hypha::CycleTime& time)
{
    // the samples of this step, in the order of their stamps
    hypha::visitArrivalsInOrder(
        [](const auto& message) { return stampNanos(message.header.stamp); },
        [&](auto port, const auto& message) {
            if constexpr (decltype(port)::value == 0) {
                if (const auto output = gyro_odometer_.input_vehicle_twist(message)) {
                    publishData(*output);
                }
            } else {
                // callback_imu: the IMU into the output frame; a sample that cannot be brought there takes no part
                // in a fusion. upstream: transform_listener.get_latest_transform(imu frame, output frame)
                const auto found = transforms.lookupLatest(message.header.frame_id, output_frame_);
                is_succeed_transform_imu_ = found.has_value();
                if (!found) {
                    HYPHA_LOG_WARN_THROTTLE(5.0, "failed to get transform from {} to {}: {}", message.header.frame_id,
                                            output_frame_, hypha::name(found.error()));
                    return;
                }
                // tf2::doTransform of a Vector3: the rotation of the transform
                const auto& r = found->transform.rotation;
                const Eigen::Quaterniond rotation(r.w, r.x, r.y, r.z);
                const Eigen::Vector3d    angular = rotation.normalized() * Eigen::Vector3d(
                    message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);

                sensor_msgs::Imu transformed = message;
                transformed.header.frame_id = output_frame_;
                transformed.angular_velocity.x = angular.x();
                transformed.angular_velocity.y = angular.y();
                transformed.angular_velocity.z = angular.z();
                transformed.angular_velocity_covariance = transformCovariance(message.angular_velocity_covariance);
                if (const auto output = gyro_odometer_.input_imu(transformed)) {
                    publishData(*output);
                }
            }
        },
        vehicle_twist, imu);

    diagnostic_updater_.update(time.now);
    return hypha::companions::stateOf(vehicle_twist, "vehicle twist", imu, "IMU");
}

void GyroOdometerNode::statusDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
    using autoware::gyro_odometer::DiagnosticsResult;
    using autoware::gyro_odometer::DiagnosticsState;
    const GyroOdometer::Status s = gyro_odometer_.take_status();

    const double vehicle_twist_time = s.vehicle_twist_arrived ? static_cast<double>(s.latest_vehicle_twist_ros_time.nanoseconds()) : std::nan("");
    const double imu_time = s.imu_arrived ? static_cast<double>(s.latest_imu_ros_time.nanoseconds()) : std::nan("");
    status.add("latest_vehicle_twist_time_stamp", vehicle_twist_time);
    status.add("latest_imu_time_stamp", imu_time);
    status.add("is_arrived_first_vehicle_twist", s.vehicle_twist_arrived);
    status.add("is_arrived_first_imu", s.imu_arrived);
    status.add("vehicle_twist_time_stamp_dt", s.latest_vehicle_twist_dt);
    status.add("imu_time_stamp_dt", s.latest_imu_dt);
    status.add("vehicle_twist_queue_size", s.vehicle_twist_queue_size);
    status.add("imu_queue_size", s.imu_queue_size);
    status.add("is_succeed_transform_imu", is_succeed_transform_imu_);
    status.add("is_frame_id_consistent", s.is_frame_id_consistent);

    DiagnosticsState state;
    state.vehicle_twist_arrived = s.vehicle_twist_arrived;
    state.imu_arrived = s.imu_arrived;
    state.is_succeed_transform_imu = is_succeed_transform_imu_;
    state.is_frame_id_consistent = s.is_frame_id_consistent;
    state.latest_vehicle_twist_dt = s.latest_vehicle_twist_dt;
    state.latest_imu_dt = s.latest_imu_dt;
    state.message_timeout_sec = message_timeout_sec_;
    state.output_frame = output_frame_;
    const DiagnosticsResult result = autoware::gyro_odometer::determine_diagnostics(state);

    std::string message;
    for (const auto& entry : result.entries) {
        message += (message.empty() ? "" : "; ") + entry.message;
    }
    status.summary(result.level, message.empty() ? std::string("OK") : message);

    if (result.level == diagnostic_msgs::DiagnosticStatus::WARN) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "{}", result.log_message);
    }
    if (result.level == diagnostic_msgs::DiagnosticStatus::ERROR) {
        HYPHA_LOG_ERROR_THROTTLE(1.0, "{}", result.log_message);
    }
}

}  // namespace autoware_gyro_odometer
