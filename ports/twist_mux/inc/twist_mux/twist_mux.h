/*********************************************************************
 * Software License Agreement (CC BY-NC-SA 4.0 License)
 *
 *  Copyright (c) 2014, PAL Robotics, S.L.
 *  All rights reserved.
 *
 *  This work is licensed under the Creative Commons
 *  Attribution-NonCommercial-ShareAlike 4.0 International License.
 *
 *  To view a copy of this license, visit
 *  http://creativecommons.org/licenses/by-nc-sa/4.0/
 *  or send a letter to
 *  Creative Commons, 444 Castro Street, Suite 900,
 *  Mountain View, California, 94041, USA.
 *********************************************************************/

/*
 * @author Enrique Fernandez
 * @author Siegfried Gevatter
 */

#ifndef TWIST_MUX_H
#define TWIST_MUX_H

#include <hypha/hypha.h>

#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>

#include <cstdint>
#include <list>
#include <string>
#include <vector>

namespace twist_mux
{

// The upstream /diagnostics status (twist_mux_diagnostics.*) is not ported: Hypha has no
// diagnostics publisher yet (issue #217).

/**
 * @brief The TwistMux class implements a top-level twist multiplexer module
 * that priorize different velocity command topic inputs according to locks.
 *
 * It is a triggered cycle: each sample of a velocity input steps it once.
 */
class TwistMux final : public hypha::CycleNode
{
public:

  /**
   * @brief One velocity input: a trigger of the cycle. Its table
   * [ports.inputs.<name>] holds its topic, its silence_ms and its priority.
   */
  struct VelocityInput
  {
    VelocityInput(hypha::Cycle& cycle, const std::string& name);

    /// hasExpired() || (getPriority() < lock_priority): usable() is false once silence_ms
    /// has passed since the newest sample, and before the first one.
    bool isMasked(int64_t lock_priority) const
    {
      return !this->port.usable() || (this->priority < lock_priority);
    }

    std::string                           name;
    int64_t                               priority;
    hypha::Arrivals<geometry_msgs::Twist> port;
  };

  /**
   * @brief One lock input: it holds the newest value of its topic. A lock with no
   * silence_ms in its table (timeout 0.0 in ROS 1) never expires.
   */
  struct LockInput
  {
    LockInput(hypha::Cycle& cycle, const std::string& name);

    /// hasExpired() || getMessage().data. An expiring lock is locked until it is usable;
    /// a lock that never expires is free until its first message.
    bool isLocked() const
    {
      const bool expired = this->expires && !this->port.usable();
      return expired || (this->port.usable() && this->port->data);
    }

    std::string                   name;
    bool                          expires;
    int64_t                       priority;
    hypha::Latest<std_msgs::Bool> port;
  };

  /// The name of the lock that safety_watchdog sets: a lock input made when `[ports.inputs.safety]` exists.
  static constexpr const char* kSafetyLock = "safety";

  /**
   * @brief The inputs are named by the tables of the parameter file; a table cannot be
   * enumerated, so the names are given here.
   */
  TwistMux(const std::vector<std::string>& velocity_names, const std::vector<std::string>& lock_names);

  /// The step: the callback of each velocity input that fired.
  hypha::State step(const hypha::CycleTime&) override;

  /// The velocity input named @p name.
  VelocityInput& velocity(const std::string& name);

  /// The lock input named @p name.
  LockInput& lock(const std::string& name);

  hypha::Output<geometry_msgs::Twist> cmd_vel_out{*this, "cmd_vel_out"};

private:

  static int64_t priorityOf(const std::string& name);

  void velocityCallback(const VelocityInput& velocity, const geometry_msgs::Twist& msg);

  int64_t getLockPriority();

  bool hasPriority(const VelocityInput& twist);

  std::list<VelocityInput> velocity_inputs_;
  std::list<LockInput>     lock_inputs_;
};

} // namespace twist_mux

#endif // TWIST_MUX_H
