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

// The velocity multiplexer (upstream include/twist_mux/twist_mux.h, class TwistMux). The
// velocity inputs and the locks are the entries of the TOML lists `topics` and `locks`; each
// input is one subscription, and each arriving velocity is forwarded when it is selected.

#pragma once

#include <hypha/hypha.h>

#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <twist_mux/selection.h>

#include <cstddef>
#include <vector>

namespace twist_mux {

class TwistMux final : public hypha::ApplicationNode
{
  public:
    // Reads the velocity inputs and the locks. The bus is not joined yet.
    TwistMux();

    // Creates one subscription for each input and the output publisher.
    // GAP: the upstream /diagnostics status (a 1 Hz diagnostic_updater timer) is not ported:
    // hypha has no diagnostics publisher (reports/twist_mux.md).
    void setup(hypha::Node& node) override;

    void onVelocity(size_t index, const geometry_msgs::TwistConstPtr& msg);
    void onLock(size_t index, const std_msgs::BoolConstPtr& msg);

  private:
    void publishTwist(const geometry_msgs::TwistConstPtr& msg);

    std::vector<Velocity> velocities_;
    std::vector<Lock>     locks_;

    std::vector<hypha::Subscriber<geometry_msgs::Twist>> velocity_subs_;
    std::vector<hypha::Subscriber<std_msgs::Bool>>       lock_subs_;
    hypha::Publisher<geometry_msgs::Twist>               cmd_pub_;
};

}  // namespace twist_mux
