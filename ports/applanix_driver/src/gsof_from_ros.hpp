#pragma once

// hypha port: the GSOF records of the driver from their recorded messages: the inverse of upstream's toRosMessage
// (src/applanix_driver_ros/conversions.cpp), field for field. A bag of the Leo Drive Isuzu vehicle holds the INS solution as these
// messages, as the driver published them; the replay node gives them back to upstream's conversions as the records the driver parsed.
// The record header (type and length of the GSOF stream) is not in the message and stays zero. (UPSTREAM.md, "The replay".)

#include <applanix_msgs/msg/navigation_performance_gsof50.hpp>
#include <applanix_msgs/msg/navigation_solution_gsof49.hpp>

#include "applanix_driver/gsof/message.h"

namespace applanix_driver_ros {

applanix_driver::gsof::GpsTime fromRosMessage(const applanix_msgs::msg::GpsTimeGsof& gps_time);
applanix_driver::gsof::Status fromRosMessage(const applanix_msgs::msg::StatusGsof& status);
applanix_driver::gsof::InsSolution fromRosMessage(const applanix_msgs::msg::NavigationSolutionGsof49& sol);
applanix_driver::gsof::InsSolutionRms fromRosMessage(const applanix_msgs::msg::NavigationPerformanceGsof50& rms);

}  // namespace applanix_driver_ros
