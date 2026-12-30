#ifndef TRACKER_HOST_TRACKER_HOST_H
#define TRACKER_HOST_TRACKER_HOST_H

#include <hypha/hypha.h>

#include <mrs_msgs/DynamicsConstraints.h>
#include <mrs_msgs/Reference.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <tracker_host_msgs/HostStatus.h>

#include <mrs_uav_managers/tracker.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tracker_host
{

/// The smallest host that makes the trackers run: the part of upstream's ControlManager that
/// owns the trackers, hands them the UAV state, switches between them and forwards the commands.
/// It is not a port of ControlManager: it has no controllers, no safety area, no transforms and no
/// failsafe, and its commands arrive on topics because native services do not exist yet (Hypha #132).
///
/// One step for each `uav_state` (a fallback step after its `silence_ms`). The trackers named in
/// the parameter file `trackers` are built in the constructor; the tracker named `null_tracker`
/// is active at the start.
class TrackerHost final : public hypha::CycleNode {

public:
  TrackerHost();

  void setup(hypha::Node &node) override;
  hypha::State step(const hypha::CycleTime &time) override;

  /// The trigger: one step per sample.
  hypha::Arrivals<mrs_msgs::UavState> uav_state{*this, "uav_state"};

  // The commands, one topic each in place of one service of ControlManager. They have no age limit and are advisory:
  // they come when an operator sends them, so a silent one does not degrade the state of the node.
  hypha::Arrivals<mrs_msgs::Reference>           goto_reference{*this, "goto_reference", hypha::advisory};
  hypha::Arrivals<std_msgs::String>              switch_tracker{*this, "switch_tracker", hypha::advisory};
  hypha::Arrivals<std_msgs::Empty>               hover{*this, "hover", hypha::advisory};
  hypha::Arrivals<mrs_msgs::DynamicsConstraints> constraints{*this, "constraints", hypha::advisory};

  hypha::Output<mrs_msgs::TrackerCommand>   tracker_cmd{*this, "tracker_cmd"};
  hypha::Output<tracker_host_msgs::HostStatus> status{*this, "status"};

private:
  struct Slot
  {
    std::string                                name;
    std::unique_ptr<mrs_uav_managers::Tracker> tracker;
  };

  /// The result of the command is what a service would have answered.
  void answer(const std::string &command, const mrs_uav_managers::Result &result);

  mrs_uav_managers::Result switchTracker(const std::string &tracker_name);
  mrs_uav_managers::Result setReference(const mrs_msgs::Reference &reference);
  void                     setConstraints(const mrs_msgs::DynamicsConstraints &constraints);
  void                     control(const mrs_msgs::UavState &state, const hypha::CycleTime &time);
  void                     updateTrackers(const hypha::CycleTime &time);
  void                     publishStatus(const hypha::CycleTime &time);

  std::vector<Slot> trackers_;
  size_t            null_tracker_idx_   = 0;
  size_t            active_tracker_idx_ = 0;

  mrs_msgs::UavState                      uav_state_;
  bool                                    got_uav_state_ = false;
  std::optional<mrs_msgs::TrackerCommand> last_tracker_cmd_;

  std::string last_command_;
  bool        last_success_ = true;
  std::string last_message_;
};

}  // namespace tracker_host

#endif
