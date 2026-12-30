#pragma once

/// @file
/// Mission: what the formation does, one step of the parameter file after another: a plan, or a hover where the last one
/// ended. It starts once the aircraft fly, and until then has them hover where the first plan starts.
///
///   in   airborne  std_msgs/Bool
///   in   health    slung_load_msgs/Health: only while it is ready a plan begins, and one that is announced is taken back
///   out  maneuver  slung_load_msgs/Maneuver, at every step, so that a node that starts late or misses one has the next
///   out  done      std_msgs/Bool, latched: true once all steps are flown; never with `repeat`

#include "slung_load/messages.h"

#include <std_msgs/Bool.h>

#include "slung_load_msgs/Health.h"
#include "slung_load_msgs/Maneuver.h"

#include <optional>

namespace slung_load {

class Mission final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a step that is neither a plan of the file nor a hover, no plan at all, or a plan
  ///         that does not start where the one before it ends
  Mission();

  hypha::Latest<std_msgs::Bool>            airborne{*this, "airborne", hypha::advisory, hypha::unsupervised};
  hypha::Latest<slung_load_msgs::Health>   health{*this, "health", hypha::advisory};
  hypha::Output<slung_load_msgs::Maneuver> maneuver{*this, "maneuver"};
  hypha::Output<std_msgs::Bool>            done{*this, "done", hypha::latched};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  struct Step
  {
    std::string plan;  ///< empty: a hover
    double      hover_s{0.0};
  };
  bool ready() const;
  void begin(double now);

  std::map<std::string, Plan> plans_;
  std::vector<Step>           steps_;
  double                      lead_s_;
  bool                        repeat_;
  std::optional<size_t>       current_;
  double                      until_{0.0};
  bool                        begun_{false};  ///< the step; a plan waits for `ready`
  slung_load_msgs::Maneuver   order_;
};

}  // namespace slung_load
