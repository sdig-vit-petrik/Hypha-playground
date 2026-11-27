#include <mrs_uav_managers/null_tracker.h>

#include <hypha_log/hypha_log.h>

#include <sstream>

HYPHA_LOG_MODULE_INIT("null_tracker")

namespace mrs_uav_managers
{

// | ------------------- trackers interface ------------------- |

/* //{ activate() */

Result NullTracker::activate([[maybe_unused]] const std::optional<mrs_msgs::TrackerCommand> &last_tracker_cmd) {

  std::stringstream ss;
  ss << "activated";

  HYPHA_LOG_INFO("{}", ss.str());
  is_active = true;

  return {true, ss.str()};
}

//}

/* //{ deactivate() */

void NullTracker::deactivate() {

  HYPHA_LOG_INFO("deactivated");
  is_active = false;
}

//}

/* //{ update() */

std::optional<mrs_msgs::TrackerCommand> NullTracker::onUpdate([[maybe_unused]] const mrs_msgs::UavState &uav_state,
                                                              [[maybe_unused]] const ControlOutput      &last_control_output,
                                                              [[maybe_unused]] const StepContext        &context) {

  return {};
}

//}

/* //{ getStatus() */

mrs_msgs::TrackerStatus NullTracker::getStatus() const {

  mrs_msgs::TrackerStatus tracker_status;

  tracker_status.active            = is_active;
  tracker_status.callbacks_enabled = callbacks_enabled;

  return tracker_status;
}

//}

/* //{ enableCallbacks() */

Result NullTracker::enableCallbacks(bool enable) {

  Result res;

  std::stringstream ss;

  if (enable != callbacks_enabled) {

    callbacks_enabled = enable;

    ss << "callbacks " << (callbacks_enabled ? "enabled" : "disabled");

    HYPHA_LOG_DEBUG("{}", ss.str());

  } else {

    ss << "callbacks were already " << (callbacks_enabled ? "enabled" : "disabled");
  }

  res.message = ss.str();
  res.success = true;

  return res;
}

//}

}  // namespace mrs_uav_managers
