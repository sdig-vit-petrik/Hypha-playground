#include "play_catch/stroke.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <optional>

namespace play_catch {

Stroke::Values Stroke::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  Values                  values;
  for (size_t k = 0; k < kCount; ++k) {
    values[k] = file.view("stroke").required<double>(kValues[k].name);
  }
  return values;
}

Course Stroke::from(double time, const Motion& now, double meets, const Vec2& place, const Push& push, double brake) const
{
  return this->from(time, now, meets, place, push, brake, 1.0);
}

Course Stroke::towards(double time, const Motion& now, double meets, const Vec2& place, double brake) const
{
  constexpr double kEnough = 0.15;  // rad
  constexpr double kAfter = 0.15;   // s after the ball has come
  std::optional<Course> best;
  double                most = -1e9;
  for (const double along : {1.0, 0.7, 0.4, 0.1}) {
    Course       course = this->from(time, now, meets, place, {}, brake, along);
    const double room = this->room(course, meets + kAfter);
    if (room > most) {
      most = room;
      best = std::move(course);
    }
    if (most > kEnough) {
      break;
    }
  }
  return *best;
}

double Stroke::room(const Course& course, double end) const
{
  constexpr double kStep = 0.03, kSmall = 0.002;
  constexpr double kHangs = 0.3;  // rad: so far down go the strings of a net that is loose and moves
  const double     touches = std::atan2(-setup_.aircraft.uav_hook.z(), setup_.aircraft_radius);
  double           least = 1e9;
  for (double t = course.start(); t < end; t += kStep) {
    const Motion now = course.at(t);
    for (int i = 0; i < kAircraft; ++i) {
      const auto place = [&](double h) { return placeOf(setup_, now.pose + now.velocity * h + now.acceleration * (h * h / 2), i); };
      const Vec3 here = place(0);
      const Vec3 up = ((place(kSmall) - 2 * here + place(-kSmall)) / (kSmall * kSmall) + Vec3(0, 0, setup_.aircraft.gravity)).normalized();
      const Vec3 inward = (now.pose.middle - setup_.aircraft.uav_hook - here).normalized();
      const Vec3 string = std::cos(kHangs) * inward - std::sin(kHangs) * Vec3::UnitZ();
      least = std::min(least, touches - std::asin(std::clamp(string.dot(up), -1.0, 1.0)));
    }
  }
  return least;
}

Course Stroke::from(double time, const Motion& now, double meets, const Vec2& place, const Push& push, double brake, double part) const
{
  const Vec2   to = setup_.kid.at - place, a = to.normalized(), left(-a.y(), a.x());
  const double since = time - meets;
  const auto   along = [&](double x, double z) { return Vec3(x * a.x(), x * a.y(), z); };
  const Vec3   here(place.x(), place.y(), setup_.wait.z());
  const Pose   come{here + along(v_[0], v_[1]), v_[4] * a, v_[5] * taut_}, come_v{part * along(v_[2], v_[3]), Vec2::Zero(), 0};
  const Pose   turn{here + along(v_[7], v_[8]), v_[11] * a, v_[12] * taut_}, turn_v{along(v_[9], v_[10]), Vec2::Zero(), 0};
  Pose         away{here + along(v_[14], v_[15]), v_[20] * a, v_[22] * taut_};
  Pose         away_v{along(v_[16], v_[17]), v_[21] * a, v_[23]};
  const Pose   away_a{along(v_[18], v_[19]), Vec2::Zero(), 0};
  // from farther away the net goes faster towards the kid, and no faster up: the ball is in the air for the same time
  const double farther = v_[24] * (to.norm() - 5.0);
  away_v.middle.head<2>() += (farther + push.velocity.x()) * a + push.velocity.y() * left;
  away.middle.head<2>() += (kSooner * v_[13] * farther + push.place.x()) * a + push.place.y() * left;

  // each leg has the least jerk: what is left of it is the same path when it is planned again from a point on it
  Course course(time, now);
  if (since < 0) {
    course.pass(come, come_v, -since);
  }
  if (since < v_[6]) {
    course.pass(turn, turn_v, v_[6] - std::max(0.0, since));
  }
  course.to({away, away_v, away_a}, this->throws() - std::max(v_[6], since));
  return course.rest(brake * v_[25], {Vec3::Zero(), v_[26] * a, v_[27] * taut_});  // the ball leaves the net while it is braked
}

}  // namespace play_catch
