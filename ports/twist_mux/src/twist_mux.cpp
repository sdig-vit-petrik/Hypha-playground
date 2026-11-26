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

// Upstream src/twist_mux.cpp: the node of the multiplexer. The selection is in selection.h.

#include <twist_mux/twist_mux.h>

#include <algorithm>
#include <cstddef>
#include <string>

HYPHA_LOG_MODULE_INIT("twist_mux")

namespace twist_mux {
namespace {

/// The callback of one velocity input: the index of its entry in velocities_.
struct VelocityCallback
{
    TwistMux* mux;
    size_t    index;

    void operator()(const geometry_msgs::TwistConstPtr& msg) const
    {
        this->mux->onVelocity(this->index, msg);
    }
};

/// The callback of one lock: the index of its entry in locks_.
struct LockCallback
{
    TwistMux* mux;
    size_t    index;

    void operator()(const std_msgs::BoolConstPtr& msg) const
    {
        this->mux->onLock(this->index, msg);
    }
};

}  // namespace

TwistMux::TwistMux()
{
    /// Get topics and locks:
    for (const hypha::ConfigView& topic : hypha::config().list("topics")) {
        const std::string name = topic.required<std::string>("name");
        const int         priority = topic.required<int>("priority");
        this->velocities_.push_back({name, std::clamp(priority, 0, 255)});
    }
    for (const hypha::ConfigView& lock : hypha::config().list("locks")) {
        const std::string name = lock.required<std::string>("name");
        const int         priority = lock.required<int>("priority");
        this->locks_.push_back({name, std::clamp(priority, 0, 255), false});
    }
}

void TwistMux::setup(hypha::Node& node)
{
    // GAP: upstream subscribed with queue size 1; hypha has no queue size, and the default
    // policy queues 32 samples (reports/twist_mux.md).
    for (size_t index = 0; index < this->velocities_.size(); ++index) {
        this->velocity_subs_.push_back(node.subscribe<geometry_msgs::Twist>(
            this->velocities_[index].name, VelocityCallback{this, index}
        ));
    }
    for (size_t index = 0; index < this->locks_.size(); ++index) {
        this->lock_subs_.push_back(
            node.subscribe<std_msgs::Bool>(this->locks_[index].name, LockCallback{this, index})
        );
    }

    /// Publisher for output topic:
    this->cmd_pub_ = node.advertise<geometry_msgs::Twist>("cmd_vel_out");
}

void TwistMux::onVelocity(size_t index, const geometry_msgs::TwistConstPtr& msg)
{
    // Check if this twist has priority.
    // Note that we have to check all the locks because they might time out
    // and since we have several topics we must look for the highest one in
    // all the topic list; so far there's no O(1) solution.
    // BLOCKER: the timeouts are not ported, reports/twist_mux.md.
    if (hasPriority(this->velocities_, this->locks_, this->velocities_[index].name)) {
        this->publishTwist(msg);
    }
}

void TwistMux::onLock(size_t index, const std_msgs::BoolConstPtr& msg)
{
    // BLOCKER: the time of the lock's last message, kept upstream for its timeout, is not kept
    // here: reports/twist_mux.md.
    this->locks_[index].locked = msg->data;
}

void TwistMux::publishTwist(const geometry_msgs::TwistConstPtr& msg)
{
    if (!this->cmd_pub_.publish(*msg)) {
        HYPHA_LOG_WARN_THROTTLE(
            1.0, "cmd_vel_out not sent: {}", this->cmd_pub_.lastPublishStatus().name()
        );
    }
}

}  // namespace twist_mux
