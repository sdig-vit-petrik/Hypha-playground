#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("gnss_poser")

#include "autoware_gnss_poser/gnss_poser_node.h"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>

namespace autoware_gnss_poser {

namespace {

namespace constraints = hypha::constraints;
using autoware::gnss_poser::GNSSPoser;

// The life sign of a fix: its stamp, which the receiver sets once per measurement. A driver that repeats its last fix
// repeats the stamp. An invalid stamp is -1, so a repeated one is stagnant too.
struct FixStamp
{
    int64_t operator()(const sensor_msgs::NavSatFix& message) const
    {
        const std::optional<hypha::Time> stamp = hypha::fromRosTime(message.header.stamp);
        return stamp ? stamp->nanos() : -1;
    }
};

}  // namespace

// The parameters of GNSSPoser's constructor (gnss_poser_node.cpp), by their names.
GNSSPoser::Parameters GnssPoserNode::readParameters() const
{
    GNSSPoser::Parameters parameters;
    parameters.base_frame = base_frame_;
    parameters.map_frame = hypha::config().required<std::string>("map_frame", constraints::nonempty());
    parameters.use_gnss_ins_orientation = hypha::config().required<bool>("use_gnss_ins_orientation");
    parameters.buff_epoch = static_cast<int>(hypha::config().required<int64_t>("buff_epoch"));
    parameters.gnss_pose_pub_method = static_cast<int>(hypha::config().required<int64_t>("gnss_pose_pub_method"));
    return parameters;
}

GnssPoserNode::GnssPoserNode()
: base_frame_(hypha::config().required<std::string>("base_frame", constraints::nonempty())),
  gnss_base_frame_(hypha::config().required<std::string>("gnss_base_frame", constraints::nonempty())),
  poser_([this] {
      try {
          return GNSSPoser(readParameters());
      } catch (const std::invalid_argument& error) {
          // a value that is out of range: upstream's std::invalid_argument of the constructor
          throw hypha::ConfigError(error.what());
      }
  }())
{
    // Set msg_gnss_ins_orientation_stamped_ with temporary values (not to publish zero value covariances)
    initial_orientation_.orientation.rmse_rotation_x = 1.0;
    initial_orientation_.orientation.rmse_rotation_y = 1.0;
    initial_orientation_.orientation.rmse_rotation_z = 1.0;
    // hypha port: the quaternion of a ROS 2 message is the identity until it is set; the SDK's is all zero (UPSTREAM.md,
    // edit 3)
    initial_orientation_.orientation.orientation.w = 1.0;
    // hypha port: the fix comes through the receiver's driver, a relay (UPSTREAM.md, "A life sign on the fix")
    fix.setAlive(FixStamp{});
}

void GnssPoserNode::setup(hypha::Node&)
{
    this->setTrigger(this->fix);
}

hypha::State GnssPoserNode::step(const hypha::CycleTime&)
{
    // callback_map_projector_info
    if (map_projector_info.fresh()) {
        poser_.callback_map_projector_info(*map_projector_info);
    }
    // callback_gnss_ins_orientation_stamped: the last one is the one in use
    const autoware_sensing_msgs::GnssInsOrientationStamped& orientation =
        autoware_orientation.valueOr(initial_orientation_);

    // hypha port: a fix whose stamp has not changed for `stagnation_ms` is the driver's last one again, not a measurement
    if (fix.stagnant()) {
        return hypha::degraded("the fix is stagnant");
    }
    for (const sensor_msgs::NavSatFix& message : fix.samples()) {
        // get_static_transform: the transform of the base link in the antenna frame at the stamp of the fix; none
        // found, or the same frame, is the identity
        const auto base_in_gnss = [&](const std::string& gnss_frame, const builtin_interfaces::msg::Time& stamp) {
            geometry_msgs::Transform identity;
            identity.rotation.w = 1.0;
            if (gnss_frame == base_frame_) {
                return identity;
            }
            const std::optional<hypha::Time> at = hypha::fromRosTime(stamp);
            const auto found = at ? transforms.lookup(gnss_frame, base_frame_, *at) : std::unexpected(hypha::TransformError::InvalidFrame);
            if (!found) {
                HYPHA_LOG_WARN_THROTTLE(1.0, "{}", hypha::name(found.error()));
                HYPHA_LOG_WARN_THROTTLE(1.0, "Please publish TF {} to {}", gnss_frame, base_frame_);
                return identity;
            }
            return found->transform;
        };

        const GNSSPoser::Result result = poser_.callback_nav_sat_fix(message, orientation, base_in_gnss);

        switch (result.outcome) {
            case GNSSPoser::Outcome::NoProjectorInfo:
                HYPHA_LOG_WARN_THROTTLE(1.0, "map_projector_info has not been received yet. Check if the map_projection_loader is successfully launched.");
                break;
            case GNSSPoser::Outcome::LocalProjector:
                HYPHA_LOG_ERROR_THROTTLE(5.0, "map_projector_info is local projector type. Unable to convert GNSS pose.");
                break;
            case GNSSPoser::Outcome::NotFixed:
                HYPHA_LOG_WARN_THROTTLE(1.0, "Not Fixed Topic. Skipping Calculate.");
                break;
            case GNSSPoser::Outcome::Buffering:
                HYPHA_LOG_WARN_THROTTLE(1.0, "Buffering Position. Output Skipped.");
                break;
            case GNSSPoser::Outcome::Posed:
                break;
        }
        if (result.fixed) {
            gnss_fixed.send(*result.fixed);
        }
        if (result.pose) {
            gnss_pose.send(*result.pose);
            gnss_pose_cov.send(*result.pose_cov);

            // publish_tf: broadcast map to gnss_base_link, with the pose of the base link, as upstream does
            geometry_msgs::TransformStamped transform_stamped;
            transform_stamped.header.frame_id = result.pose->header.frame_id;
            transform_stamped.child_frame_id = gnss_base_frame_;
            transform_stamped.header.stamp = result.pose->header.stamp;
            transform_stamped.transform.translation.x = result.pose->pose.position.x;
            transform_stamped.transform.translation.y = result.pose->pose.position.y;
            transform_stamped.transform.translation.z = result.pose->pose.position.z;
            transform_stamped.transform.rotation = result.pose->pose.orientation;
            tf2_msgs::TFMessage tf_message;
            tf_message.transforms.push_back(transform_stamped);
            tf.send(tf_message);
        }
    }
    return hypha::companions::stateOf(map_projector_info, "map projector info", fix, "fix");
}

}  // namespace autoware_gnss_poser
