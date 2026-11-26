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

// The selection of twist_mux: which velocity input is forwarded, from the locks and the
// priorities. Upstream src/twist_mux.cpp (TwistMux::getLockPriority and TwistMux::hasPriority)
// over plain data. The expiry of an input (upstream TopicHandle_::hasExpired) is not here: a
// callback input of an ApplicationNode has no age limit, see reports/twist_mux.md (BLOCKER).

#pragma once

#include <string>
#include <vector>

namespace twist_mux {

/// A velocity input: its name and its priority in the range [0, 255].
struct Velocity
{
    std::string name;
    int         priority;
};

/// A lock input: its name, its priority in the range [0, 255], and whether its last message
/// locked.
struct Lock
{
    std::string name;
    int         priority;
    bool        locked;
};

/// max_element on the priority of lock topic handles satisfying that is locked:
inline int lockPriority(const std::vector<Lock>& locks)
{
    int priority = 0;
    for (const Lock& lock : locks) {
        if (lock.locked && priority < lock.priority) {
            priority = lock.priority;
        }
    }
    return priority;
}

/// Whether the velocity input @p name is the one selected.
inline bool hasPriority(
    const std::vector<Velocity>& velocities, const std::vector<Lock>& locks, const std::string& name
)
{
    const int lockPriorityValue = lockPriority(locks);

    int         priority = 0;
    std::string velocityName = "NULL";

    /// max_element on the priority of velocity topic handles satisfying
    /// that is NOT masked by the lock priority:
    for (const Velocity& velocity : velocities) {
        const bool masked = velocity.priority < lockPriorityValue;
        if (!masked && priority < velocity.priority) {
            priority = velocity.priority;
            velocityName = velocity.name;
        }
    }

    return name == velocityName;
}

}  // namespace twist_mux
