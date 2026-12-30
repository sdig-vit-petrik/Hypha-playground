#pragma once

/// @file
/// FormationController: one filter that hears every sample of every sensor (JointPair) and one gain over the whole machine (WholeLaw), 1000 times a second.
///
///   in   uav1_imu ..       sensor_msgs/Imu
///   in   uav1_tension ..   geometry_msgs/WrenchStamped: the load cells as they are, force.z
///   in   uav1_counted ..   slung_load_msgs/RotorSpeeds, as the motors turn
///   in   uav1_fix ..       slung_load_msgs/Fix
///   in   load_imu          sensor_msgs/Imu. The trigger, every 2 ms; between two of them, or without them, it steps by itself.
///   in   ranges            slung_load_msgs/Ranges
///   in   maneuver          slung_load_msgs/Maneuver: a plan of the parameter file and its start, or a hover where one begins or ends
///   in   airborne          std_msgs/Bool: only then a cable that does not pull is a broken one
///   out  uav1_command ..   slung_load_msgs/RotorSpeeds, for the aircraft to pass on. Its stamp is the time of the newest samples in it. Nothing before all has hung still
///                          for settle_s, or when nothing has been heard for 0.1 s: the aircraft then fly by themselves.
///   out  formation         slung_load_msgs/FormationState, for every second sample
///   out  uav1_pull ..      geometry_msgs/WrenchStamped, with it: the pull of each cable as the filter has it, force.z. In a world that is not that of the file a load cell alone
///                          is soon doubted; the filter weighs it against all else
///   out  step_ms           std_msgs/Float64: how long this step took, all of it, by the clock on the wall
///   out  step_cpu_ms       std_msgs/Float64: the same by the processor time of the thread

#include "slung_load/orders.h"
#include "slung_load/tick_gatherer.h"
#include "slung_load/whole_law.h"

#include <geometry_msgs/WrenchStamped.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>

#include "slung_load_msgs/Fix.h"
#include "slung_load_msgs/Ranges.h"
#include "slung_load_msgs/RotorSpeeds.h"

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace slung_load {

class FormationController final : public hypha::CycleNode
{
public:
  /// Reads the designs of its plans, or makes them, which takes minutes. @throws hypha::ConfigError for a file or a value that is wrong
  FormationController();

  // deques: a port is neither copied nor moved
  std::deque<hypha::Arrivals<sensor_msgs::Imu>>             imu;
  std::deque<hypha::Arrivals<geometry_msgs::WrenchStamped>> tension;
  std::deque<hypha::Arrivals<slung_load_msgs::RotorSpeeds>> counted;
  std::deque<hypha::Arrivals<slung_load_msgs::Fix>>         fix;
  hypha::Arrivals<slung_load_msgs::Ranges>                  ranges{*this, "ranges", hypha::perStep(32)};
  hypha::Arrivals<sensor_msgs::Imu>                         load_imu{*this, "load_imu", hypha::perStep(32)};
  hypha::Latest<slung_load_msgs::Maneuver>                  maneuver{*this, "maneuver", hypha::advisory};
  hypha::Latest<std_msgs::Bool>                             airborne{*this, "airborne", hypha::advisory, hypha::unsupervised};
  std::deque<hypha::Output<slung_load_msgs::RotorSpeeds>>   commands;
  std::deque<hypha::Output<geometry_msgs::WrenchStamped>>   pulls;
  hypha::Output<slung_load_msgs::FormationState>            formation{*this, "formation"};
  hypha::Output<std_msgs::Float64>                          step_ms{*this, "step_ms"};
  hypha::Output<std_msgs::Float64>                          step_cpu_ms{*this, "step_cpu_ms"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  void hear(double now);
  void obey(double now, const Vec3& load);
  hypha::State decide(double now);

  Vehicle                                                       vehicle_;
  Orders                                                        orders_;
  double                                                        settle_s_;
  std::map<std::string, whole::Course>                         courses_;
  TickGatherer                                                  ticks_;
  JointPair                                                     filter_;
  whole::WholeLaw                                               law_;
  std::array<Rotors, kUavs>                                     turning_{};  ///< as last counted
  bool                                                          begun_{false};  ///< the plan that is ordered, or the hover before it is flown
  std::optional<double>                                         since_;      ///< the time of the first estimate
  uint64_t                                                      heard_{0};   ///< ticks
  bool                                                          blind_{false}, lost_{false}, wild_{false};  ///< said so already
};

}  // namespace slung_load
