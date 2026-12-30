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

#include <twist_mux/twist_mux.h>
#include <hypha/companions/node_state.h>
#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <stdexcept>

HYPHA_LOG_MODULE_INIT("twist_mux")

namespace twist_mux
{

TwistMux::VelocityInput::VelocityInput(hypha::Cycle& cycle, const std::string& name)
  : name(name)
  , priority(priorityOf(name))
  , port(cycle, name, hypha::advisory)
{}

TwistMux::LockInput::LockInput(hypha::Cycle& cycle, const std::string& name)
  : name(name)
  , expires(hypha::config("ports.inputs." + name).optional<int64_t>("silence_ms").has_value())
  , priority(priorityOf(name))
  , port(cycle, name, hypha::unsupervised(!this->expires))
{}

TwistMux::TwistMux(const std::vector<std::string>& velocity_names, const std::vector<std::string>& lock_names)
{
  for (const std::string& name : velocity_names)
  {
    this->velocity_inputs_.emplace_back(*this, name);
  }
  for (const std::string& name : lock_names)
  {
    this->lock_inputs_.emplace_back(*this, name);
  }
  // The lock of safety_watchdog (ports/safety_watchdog), when the parameter file has its table: an
  // input that expires is locked, so a watchdog that dies stops the robot. Without the table, none.
  const bool named = std::find(lock_names.begin(), lock_names.end(), kSafetyLock) != lock_names.end();
  if (!named && hypha::config("ports.inputs." + std::string(kSafetyLock)).optional<std::string>("topic").has_value())
  {
    this->lock_inputs_.emplace_back(*this, std::string(kSafetyLock));
  }
  for (const VelocityInput& velocity : this->velocity_inputs_)
  {
    this->setTrigger(velocity.port);
  }
}

int64_t TwistMux::priorityOf(const std::string& name)
{
  return hypha::config("ports.inputs." + name)
      .required<int64_t>("priority", hypha::constraints::range(0, 255));
}

hypha::State TwistMux::step(const hypha::CycleTime&)
{
  // The velocity input that fired holds its one sample; every other input holds none.
  for (const VelocityInput& velocity : this->velocity_inputs_)
  {
    for (const geometry_msgs::Twist& msg : velocity.port.samples())
    {
      this->velocityCallback(velocity, msg);
    }
  }
  // a lock that has expired is locked: no velocity of a lower priority passes until it is back
  for (const LockInput& lock : this->lock_inputs_)
  {
    if (lock.expires && !lock.port.usable())
    {
      return hypha::companions::stateOf(lock.port, "lock " + lock.name);
    }
  }
  return hypha::ready();
}

void TwistMux::velocityCallback(const VelocityInput& velocity, const geometry_msgs::Twist& msg)
{
  // Check if this twist has priority.
  // Note that we have to check all the locks because they might time out
  // and since we have several topics we must look for the highest one in
  // all the topic list; so far there's no O(1) solution.
  if (this->hasPriority(velocity))
  {
    this->cmd_vel_out.send(msg);
  }
}

TwistMux::VelocityInput& TwistMux::velocity(const std::string& name)
{
  for (VelocityInput& velocity : this->velocity_inputs_)
  {
    if (velocity.name == name)
    {
      return velocity;
    }
  }
  throw std::invalid_argument("no velocity input " + name);
}

TwistMux::LockInput& TwistMux::lock(const std::string& name)
{
  for (LockInput& lock : this->lock_inputs_)
  {
    if (lock.name == name)
    {
      return lock;
    }
  }
  throw std::invalid_argument("no lock input " + name);
}

int64_t TwistMux::getLockPriority()
{
  int64_t priority = 0;

  /// max_element on the priority of lock topic handles satisfying
  /// that is locked:
  for (const auto& lock_h : this->lock_inputs_)
  {
    if (lock_h.isLocked())
    {
      auto tmp = lock_h.priority;
      if (priority < tmp)
      {
        priority = tmp;
      }
    }
  }

  HYPHA_LOG_DEBUG("Priority = {}", priority);

  return priority;
}

bool TwistMux::hasPriority(const VelocityInput& twist)
{
  const auto lock_priority = getLockPriority();

  int64_t priority = 0;
  std::string velocity_name = "NULL";

  /// max_element on the priority of velocity topic handles satisfying
  /// that is NOT masked by the lock priority:
  for (const auto& velocity_h : this->velocity_inputs_)
  {
    if (!velocity_h.isMasked(lock_priority))
    {
      const auto velocity_priority = velocity_h.priority;
      if (priority < velocity_priority)
      {
        priority = velocity_priority;
        velocity_name = velocity_h.name;
      }
    }
  }

  return twist.name == velocity_name;
}

} // namespace twist_mux
