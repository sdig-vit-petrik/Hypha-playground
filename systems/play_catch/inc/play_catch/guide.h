#pragma once

/// @file
/// Guide and Thrower: where a throw will go is known before the ball has left the net, and is put right while it still can be. As a missile is guided by
/// how far it would miss if nobody steered any more, so is the net: a few times in a stroke Guide works out from what is known then where the ball
/// would pass the kid, and how much faster the net has to go for it to pass at the chest. Both are linear, and learnt in the simulator from
/// throws with random pushes (learn/README.md).

#include "play_catch/flow_planner.h"
#include "play_catch/stroke.h"

#include <Eigen/Cholesky>

#include <array>
#include <string>
#include <vector>

namespace play_catch {

///
/// What is left over is not all chance: in a world that is not quite the one of the file every throw of a rally goes astray alike. That is learnt
/// from throw to throw, by a Kalman filter for something that does not change.
class Guide
{
public:
  static constexpr int kSeen = 88;
  using Seen = Eigen::Matrix<double, kSeen, 1>;

  /// What it goes by, all of it seen from where the ball is met, towards the kid, to the left of that and up. @p push is what the net has been told.
  static Seen see(const Setup& setup, const FlowPlanner::Known& known, const FlowPlanner& planner, const Crossing& met, const Vec2& push);

  struct Step
  {
    double                         at;       ///< s after the meeting
    Vec2                           offset;   ///< m: the miss that is to be expected, too far and too far to the left, of a middling throw
    Eigen::Matrix<double, 2, kSeen> weights;
    Eigen::Matrix2d                push;     ///< m/s for each metre of it
  };
  /// [aim] of a file; none if it has none. @throws hypha::ConfigError
  static std::vector<Step> load(const std::string& path);

  Guide(const Setup& setup, std::vector<Step> steps) : setup_(setup), steps_(std::move(steps)) {}

  /// A ball comes that will be met there.
  void begin(const FlowPlanner& planner, const Crossing& met);
  /// How fast the net is to be pushed from now on, towards the kid and to the left of that, m/s. @p push is what it was until now, and
  /// what it stays if not all is known.
  Vec2 operator()(double since, const FlowPlanner::Known& known, const FlowPlanner& planner, const Crossing& met, const Vec2& push);

  /// How far each throw of this rally would go astray, m: too far, too far to the left.
  const Vec2& habit() const
  {
    return habit_;
  }

private:
  Setup               setup_;
  std::vector<Step>   steps_;
  size_t              next_{0};
  Vec2                habit_{Vec2::Zero()};
  Vec2                unsure_{0.2 * 0.2, 0.08 * 0.08};  ///< the variance of it, m^2
  std::optional<Vec2> learnt_;  ///< the miss that it has last learnt from
};

/// Draws the whole of a catch and a throw for a FlowPlanner.
class Thrower
{
public:
  /// In place of a Guide: asked every 20 ms while the ball is in the net.
  using Pusher = std::function<Vec2(double since, const FlowPlanner::Known&, const FlowPlanner&, const Crossing& met, const Vec2& push)>;

  Thrower(const Setup& setup, const Stroke::Values& values, Pusher pusher) : setup_(setup), stroke_(setup, values), pusher_(std::move(pusher)) {}
  Thrower(const Setup& setup, const Stroke::Values& values, Guide guide) : setup_(setup), stroke_(setup, values), guide_(std::move(guide)) {}
  /// @throws hypha::ConfigError
  Thrower(const Setup& setup, const std::string& file) : Thrower(setup, Stroke::load(file), Guide(setup, Guide::load(file))) {}

  std::optional<Course> operator()(const FlowPlanner::Known& known, const FlowPlanner& planner);

private:
  /// Where a ball is met that is seen to come down there: the kid throws to within its reach, which counts for more the less is seen yet.
  Crossing likely(const Crossing& seen) const;

  Setup                   setup_;
  Stroke                  stroke_;
  Pusher                  pusher_;
  std::optional<Guide>    guide_;
  std::optional<Crossing> met_;
  Stroke::Push            push_;
};

}  // namespace play_catch
