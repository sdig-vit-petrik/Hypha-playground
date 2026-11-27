#ifndef MRS_UAV_RESULT_H
#define MRS_UAV_RESULT_H

#include <string>

namespace mrs_uav_managers
{

/// The answer to a command of a plugin, what upstream returned as a service response. The tracker
/// port declares the same struct in tracker.h; when the two ports share their headers it moves here.
struct Result
{
  bool        success;
  std::string message;
};

}  // namespace mrs_uav_managers

#endif
