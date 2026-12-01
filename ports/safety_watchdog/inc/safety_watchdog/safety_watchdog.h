#pragma once

/// @file
/// SafetyWatchdog: watches the state of the nodes of a bus and locks twist_mux when one of them is
/// degraded, silent or gone. No ROS package is behind it: a supervisor of the kind a robot's launch
/// file puts beside twist_mux, written here to use what Hypha has for it, the `~/state` that each
/// node publishes (`hypha_msgs/NodeState`).
///
///   in   /<node>/state   hypha_msgs/NodeState of each node of `watch` (a topic of its own each, which
///                        also follows a node that starts after the watchdog), newest only
///   in   /*/state        the same of every node of the bus, with `watch_all` (a wildcard: the nodes
///                        that exist when the watchdog starts). A step reads one sample of it (the
///                        maxDepth of the policy of NodeState is 1, and a port's perStep may not pass
///                        it), so with N nodes of 1 Hz each `rate_hz` has to be N or more
///   in   the registry    hypha::listNodes() of raw_api.h, every `registry_period_s`: a node that is
///                        not alive is gone at once, not after `state_timeout_s`
///   out  /safety_lock    std_msgs/Bool, latched, in every step: true is locked (twist_mux's lock `safety`)
///   out  /diagnostics    one task, "Watched nodes": ERROR while locked, with the nodes and why
///
/// A node is a problem when its state is DEGRADED (an input stale or stagnant, or a check at ERROR or
/// STALE: the rule of `~/state`), or WAITING with `lock_on_waiting`, and the problem names the inputs
/// and the check that make it so. It is also a problem when it has said nothing for `state_timeout_s`
/// (a node publishes `~/state` every second), or is not alive in the registry, or, for a node of
/// `watch`, has not reported in `startup_grace_s` of the start. The lock is set in the step that
/// finds a problem and released after `release_after_s` with none (a lock that flaps is no lock).

#include <hypha/hypha.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/raw_api.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <hypha_msgs/NodeState.h>
#include <std_msgs/Bool.h>

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace safety_watchdog {

class SafetyWatchdog final : public hypha::CycleNode
{
public:
  /// What the registry says of the nodes: hypha::listNodes() unless a test gives another.
  using Registry = std::function<std::vector<hypha::NodeInfo>()>;

  /// Reads the parameter file. @throws hypha::ConfigError for a value out of range, an empty
  /// `watch` with no `watch_all`, or a node named twice.
  SafetyWatchdog();
  SafetyWatchdog(const SafetyWatchdog&) = delete;
  SafetyWatchdog& operator=(const SafetyWatchdog&) = delete;

  hypha::Output<std_msgs::Bool>                    lock{*this, "lock", hypha::latched};
  hypha::Output<diagnostic_msgs::DiagnosticArray>  diagnostics{*this, "diagnostics"};
  hypha::DiagnosticUpdater                         diagnostic_updater_;

  /// The input of a watched node, for a test to deliver on; none for a node not in `watch`.
  hypha::Arrivals<hypha_msgs::NodeState>* statePort(const std::string& node);
  /// The wildcard input, with `watch_all`; none otherwise.
  hypha::Arrivals<hypha_msgs::NodeState>* wildcardPort()
  {
    return wildcard_.get();
  }

  void setRegistry(Registry registry)
  {
    registry_ = std::move(registry);
  }

  void step(const hypha::CycleTime& time) override;

  bool locked() const
  {
    return locked_;
  }
  /// The problems of the last step, one line each: `node: why`.
  const std::vector<std::string>& problems() const
  {
    return problems_;
  }

private:
  struct Seen
  {
    uint8_t state{hypha_msgs::NodeState::INPUTS_USABLE};
    hypha::Time first;
    hypha::Time last;
    std::vector<hypha_msgs::NodeCheck> checks;
    std::vector<hypha_msgs::RequiredInput> inputs;
  };

  void ingest(const hypha_msgs::NodeState& state, const hypha::CycleTime& time);
  void pollRegistry(const hypha::CycleTime& time);
  std::vector<std::string> findProblems(const hypha::CycleTime& time) const;
  std::optional<std::string> judge(const std::string& node, const hypha::CycleTime& time, bool required) const;
  void watchedNodesDiagnostics(hypha::DiagnosticStatusWrapper& status);

  std::vector<std::string> watch_;
  std::set<std::string> ignore_;
  std::string self_;
  bool lock_on_waiting_;
  double state_timeout_s_, startup_grace_s_, release_after_s_, registry_period_s_;

  std::map<std::string, std::unique_ptr<hypha::Arrivals<hypha_msgs::NodeState>>> ports_;
  std::unique_ptr<hypha::Arrivals<hypha_msgs::NodeState>> wildcard_;

  std::map<std::string, Seen> seen_;
  Registry registry_;
  std::optional<std::set<std::string>> alive_;  ///< the nodes alive in the registry at its last poll
  std::optional<hypha::Time> next_registry_poll_;
  std::optional<hypha::Time> started_;
  std::optional<hypha::Time> healthy_since_;
  bool locked_{true};  // locked until the first step has judged: a watchdog that has not looked is no all-clear
  std::vector<std::string> problems_;
};

}  // namespace safety_watchdog
