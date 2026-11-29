#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("isuzu_adapter")

#include "autoware_system/isuzu_adapter.h"

namespace autoware_system {

namespace {
namespace constraints = hypha::constraints;
}

IsuzuAdapterNode::IsuzuAdapterNode()
: gnss_frame_id_(hypha::config().required<std::string>("gnss_frame_id", constraints::nonempty()))
{
    const auto projector = hypha::config("map_projector");
    projector_info_.projector_type = projector.required<std::string>("projector_type", constraints::nonempty());
    projector_info_.vertical_datum = projector.required<std::string>("vertical_datum", constraints::nonempty());
    projector_info_.mgrs_grid = projector.optional<std::string>("mgrs_grid", std::string());
    projector_info_.map_origin.latitude = projector.required<double>("origin_latitude", constraints::range(-90.0, 90.0));
    projector_info_.map_origin.longitude = projector.required<double>("origin_longitude", constraints::range(-180.0, 180.0));
    projector_info_.map_origin.altitude = projector.required<double>("origin_altitude", constraints::finite());
    projector_info_.scale_factor = static_cast<float>(projector.optional<double>("scale_factor", 1.0));
}

void IsuzuAdapterNode::setup(hypha::Node&)
{
    this->setTrigger(this->fix);
}

void IsuzuAdapterNode::step(const hypha::CycleTime& time)
{
    // the projection of the map, once, latched: a node that starts later gets it
    if (!projector_info_sent_) {
        map_projector_info.send(projector_info_);
        projector_info_sent_ = true;
    }

    // the fixes, on the clock of the step and in a frame of the tree
    for (const sensor_msgs::NavSatFix& message : fix.samples()) {
        sensor_msgs::NavSatFix adapted = message;
        adapted.header.stamp = time.stamp;
        adapted.header.frame_id = gnss_frame_id_;
        gnss_fix.send(adapted);
    }
}

}  // namespace autoware_system
