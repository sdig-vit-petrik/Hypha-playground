#ifndef MRS_UAV_NULL_TRACKER_H
#define MRS_UAV_NULL_TRACKER_H

#include <mrs_uav_managers/tracker.h>

namespace mrs_uav_managers
{

/// The tracker that is active while nothing flies: it gives no command.
class NullTracker : public Tracker {

public:
  Result activate(const std::optional<mrs_msgs::TrackerCommand> &last_tracker_cmd) override;
  void   deactivate() override;

  std::optional<mrs_msgs::TrackerCommand> update(const mrs_msgs::UavState &uav_state, const ControlOutput &last_control_output,
                                                 const hypha::CycleTime &time) override;
  mrs_msgs::TrackerStatus                 getStatus() const override;
  Result                                  enableCallbacks(bool enable) override;

private:
  bool is_active         = false;
  bool callbacks_enabled = false;
};

}  // namespace mrs_uav_managers

#endif
