#ifndef CONTROL_HOST_CONTROL_HOST_H
#define CONTROL_HOST_CONTROL_HOST_H

#include <hypha/hypha.h>

#include <control_host_msgs/HostStatus.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <mrs_msgs/ControllerDiagnostics.h>
#include <mrs_msgs/DynamicsConstraints.h>
#include <mrs_msgs/HwApiAttitudeRateCmd.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <std_msgs/String.h>

#include <mrs_uav_managers/controller.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace control_host
{

/// The smallest host that makes the controllers run: the part of upstream's ControlManager that owns
/// the controllers, hands them the UAV state and the command of the tracker, switches between them
/// and sends the output to the hardware API. It is not a port of ControlManager: it has no trackers
/// (their command arrives on a topic, from the tracker_host), no safety area, no transforms, no
/// failsafe trigger, no eland and no `toggle_output`, and its commands arrive on topics because
/// native services do not exist yet (Hypha #132).
///
/// One step for each `uav_state` (a fallback step after its `silence_ms`). The controllers named in
/// the parameter file `controllers` are built in the constructor; none is active at the start, the
/// topic `switch_controller` activates one. The only modality of the output is the attitude rate.
class ControlHost final : public hypha::CycleNode {

public:
  ControlHost();

  void setup(hypha::Node &node) override;
  hypha::State step(const hypha::CycleTime &time) override;

  /// The trigger: one step per sample.
  hypha::Arrivals<mrs_msgs::UavState> uav_state{*this, "uav_state"};

  /// The command of the active tracker, and the orientation of the hardware API (upstream's
  /// FailsafeController subscribed to it by itself). The newest of each is used, however old: the
  /// manager of upstream kept the last tracker command and the plugin the last orientation.
  hypha::Latest<mrs_msgs::TrackerCommand>         tracker_cmd{*this, "tracker_cmd", hypha::advisory};
  hypha::Latest<geometry_msgs::QuaternionStamped> hw_api_orientation{*this, "hw_api_orientation", hypha::advisory};

  // The commands, one topic each in place of one service of ControlManager. They have no age limit and are advisory:
  // they come when an operator sends them, so a silent one does not degrade the state of the node.
  hypha::Arrivals<std_msgs::String>              switch_controller{*this, "switch_controller", hypha::advisory};
  hypha::Arrivals<mrs_msgs::DynamicsConstraints> constraints{*this, "constraints", hypha::advisory};

  hypha::Output<mrs_msgs::HwApiAttitudeRateCmd>   attitude_rate_cmd{*this, "attitude_rate_cmd"};
  hypha::Output<mrs_msgs::ControllerDiagnostics>  controller_diagnostics{*this, "controller_diagnostics"};
  hypha::Output<control_host_msgs::HostStatus>    status{*this, "status"};

private:
  struct Slot
  {
    std::string                                   name;
    std::unique_ptr<mrs_uav_managers::Controller> controller;
  };

  /// The result of the command is what a service would have answered.
  void answer(const std::string &command, const mrs_uav_managers::Result &result);

  mrs_uav_managers::Result switchController(const std::string &controller_name, const mrs_uav_managers::StepContext &context);
  void                     setConstraints(const mrs_msgs::DynamicsConstraints &constraints);
  void                     control(const mrs_msgs::UavState &state, const mrs_uav_managers::StepContext &context);
  void                     silent(const mrs_uav_managers::StepContext &context);
  void                     updateControllers(const mrs_uav_managers::StepContext &context);
  void                     publish(const hypha::CycleTime &time);
  void                     publishStatus(const hypha::CycleTime &time);

  mrs_uav_managers::ControllerContext context_;

  std::vector<Slot>      controllers_;
  std::optional<size_t>  active_controller_idx_;

  mrs_msgs::DynamicsConstraints constraints_;

  mrs_msgs::UavState                      uav_state_;
  bool                                    got_uav_state_ = false;
  std::optional<mrs_msgs::TrackerCommand> last_tracker_cmd_;
  std::optional<geometry_msgs::QuaternionStamped> hw_api_orientation_;
  mrs_uav_managers::ControlOutput         last_control_output_;
  bool                                    output_updated_ = false;

  std::string last_command_;
  bool        last_success_ = true;
  std::string last_message_;
};

}  // namespace control_host

#endif
