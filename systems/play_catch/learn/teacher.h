#pragma once

/// @file
/// Teacher: one motion that catches the ball and throws it back, placed by where the ball comes down. Its values were found by a search in the
/// simulator (search_motion.cpp). It flies through three poses: when the ball comes, when it has been
/// stopped, and at the end of the swing; then it brakes.

#include "play_catch/flow_planner.h"

#include <hypha/hypha.h>

#include <array>
#include <string>

namespace play_catch {

class Teacher
{
public:
  struct Value
  {
    const char* name;
    double      spread;  ///< with which the search begins
  };
  /// Along the ground towards the kid (x) and up (z) from where the ball is met; radii in parts of the taut one; SI units.
  static constexpr std::array kValues{
    Value{"come_x", 0.05},   Value{"come_z", 0.05},   Value{"come_vx", 0.4},    Value{"come_vz", 0.3},     Value{"come_lean", 0.1},
    Value{"come_radius", 0.03}, Value{"turn_s", 0.04}, Value{"turn_x", 0.1},    Value{"turn_z", 0.08},     Value{"turn_vx", 0.6},
    Value{"turn_vz", 0.4},   Value{"turn_lean", 0.12}, Value{"turn_radius", 0.05}, Value{"throw_s", 0.05}, Value{"throw_x", 0.1},
    Value{"throw_z", 0.08},  Value{"throw_vx", 0.4},  Value{"throw_vz", 0.4},   Value{"throw_ax", 3.0},    Value{"throw_az", 3.0},
    Value{"throw_lean", 0.1}, Value{"throw_lean_rate", 0.5}, Value{"throw_radius", 0.03}, Value{"throw_radius_rate", 0.4}, Value{"farther", 0.05},
    Value{"stop_s", 0.12},   Value{"stop_lean", 0.1}, Value{"stop_radius", 0.03}};
  static constexpr size_t kCount = kValues.size();
  using Values = std::array<double, kCount>;

  static Values load(const std::string& path)
  {
    const hypha::ConfigFile file(path);
    Values                  values;
    for (size_t k = 0; k < kCount; ++k) {
      values[k] = file.view("teacher").required<double>(kValues[k].name);
    }
    return values;
  }

  Teacher(const Setup& setup, const Values& values) : setup_(setup), v_(values), taut_(tautRadius(setup)), plan_(0.0, {{}, {}, {}}) {}

  FlowPlanner::Action operator()(const FlowPlanner::Known& known, const FlowPlanner::Seen&, const FlowPlanner& planner)
  {
    constexpr double kLast = 0.2;  // s before the ball comes: from then on the plan stays
    constexpr double kPlace = 60.0, kVelocity = 14.0;
    const Motion     now = planner.course().at(known.time);
    if (planner.meet()->time != met_ && !planner.landed() && planner.meet()->time - known.time > kLast) {
      met_ = planner.meet()->time;
      plan_ = this->plan(known.time, now, *planner.meet());
    }
    const Motion want = plan_.at(known.time);
    return FlowPlanner::toAction(now.acceleration, plan_.at(known.time + FlowPlanner::kTick).acceleration + (want.pose - now.pose) * kPlace +
                                                      (want.velocity - now.velocity) * kVelocity);
  }

private:
  Course plan(double time, const Motion& now, const Crossing& meet) const
  {
    const Vec2   to = setup_.kid.at - meet.place, a = to.normalized();
    const double farther = 1 + v_[24] * (to.norm() - 5.0);
    const auto   along = [&](double x, double z) { return Vec3(x * a.x(), x * a.y(), z); };
    const Vec3   here(meet.place.x(), meet.place.y(), setup_.wait.z());
    const Pose   come{here + along(v_[0], v_[1]), v_[4] * a, v_[5] * taut_}, come_v{along(v_[2], v_[3]), Vec2::Zero(), 0};
    const Pose   turn{here + along(v_[7], v_[8]), v_[11] * a, v_[12] * taut_}, turn_v{along(v_[9], v_[10]), Vec2::Zero(), 0};
    const Pose   away{here + along(v_[14], v_[15]), v_[20] * a, v_[22] * taut_};
    const Pose   away_v{farther * along(v_[16], v_[17]), v_[21] * a, v_[23]}, away_a{farther * along(v_[18], v_[19]), Vec2::Zero(), 0};
    Course       course(time, now);
    course.pass(come, come_v, meet.time - time).pass(turn, turn_v, v_[6]).to({away, away_v, away_a}, v_[13]);
    // the ball leaves the net while it is braked
    return course.rest(v_[25], {Vec3::Zero(), v_[26] * a, v_[27] * taut_});
  }

  Setup  setup_;
  Values v_;
  double taut_;
  Course plan_;
  double met_{-1.0};  ///< the time of the crossing that the plan is for
};

}  // namespace play_catch
