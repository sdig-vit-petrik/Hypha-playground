#include "play_catch/view.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <span>
#include <sstream>

HYPHA_LOG_MODULE_INIT("catch_view")

namespace play_catch {

namespace {

constexpr const char* kWorld = "world";
constexpr double      kTrail = 2.5;             // s
constexpr double      kPredictionStep = 0.04;   // s
constexpr int         kPredictionMost = 50;     // steps
constexpr int         kEdgesMost = 32;

std::string contentsOf(const std::string& path)
{
  std::ifstream in(path);
  if (!in) {
    throw hypha::ConfigError("catch_view: cannot open " + path);
  }
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

nav_msgs::Path pathThrough(const auto& points, const hypha_msgs::RosTime& stamp)
{
  nav_msgs::Path path;
  path.header.stamp = stamp;
  path.header.frame_id = kWorld;
  for (const Vec3& point : points) {
    auto& pose = path.poses.emplace_back();
    pose.header = path.header;
    slung_load::toMessage(point, pose.pose.position);
    pose.pose.orientation.w = 1.0;
  }
  return path;
}

/// Nothing for what no frame can be made of.
std::optional<UavState> soundState(const hypha::Latest<nav_msgs::Odometry>& port)
{
  if (!port.has()) {
    return std::nullopt;
  }
  UavState     state = slung_load::fromMessage(port.lastKnown());
  const double size = state.attitude.norm();
  if (!state.position.allFinite() || !std::isfinite(size) || size < 1e-6) {
    return std::nullopt;
  }
  state.attitude.normalize();
  return state;
}

}  // namespace

std::vector<int> threads(int edges)
{
  const auto       index = [edges](int i, int j) { return i * (edges + 1) - i * (i - 1) / 2 + j; };
  std::vector<int> way;
  for (int i = 0; i <= edges; ++i) {  // to and fro along the rows, from corner 0 to corner 1
    for (int j = 0; j <= edges - i; ++j) {
      way.push_back(index(i, i % 2 == 0 ? j : edges - i - j));
    }
  }
  for (int j = 0; j <= edges; ++j) {  // across them, to corner 2
    for (int i = 0; i <= edges - j; ++i) {
      way.push_back(index(j % 2 == 0 ? edges - j - i : i, j));
    }
  }
  for (int s = edges; s >= 0; --s) {  // and aslant, back to corner 0
    for (int k = 0; k <= s; ++k) {
      const int i = (edges - s) % 2 == 0 ? k : s - k;
      way.push_back(index(i, s - i));
    }
  }
  return way;
}

CatchView::CatchView() : setup_(Setup::load(hypha::config().path("world_file")))
{
  description_.data = contentsOf(hypha::config().path("urdf_file"));
  for (int i = 1; i <= kAircraft; ++i) {
    aircraft.emplace_back(*this, "aircraft" + std::to_string(i));
  }
  this->setRate(hypha::Hz(kRate));
}

hypha::State CatchView::step(const hypha::CycleTime& time)
{
  if (!sent_once_) {
    robot_description.send(description_);
    sent_once_ = true;
  }
  this->sendTransforms(time);
  if (net.fresh()) {
    this->sendNet(time);
  }
  this->sendBall(time);
  this->count();
  return hypha::ready();
}

void CatchView::sendTransforms(const hypha::CycleTime& time)
{
  tf2_msgs::TFMessage out;
  const auto          add = [&](const std::string& child, const hypha::Latest<nav_msgs::Odometry>& port) {
    const auto state = soundState(port);
    if (!state) {
      return;
    }
    auto& t = out.transforms.emplace_back();
    t.header.stamp = time.stamp;
    t.header.frame_id = kWorld;
    t.child_frame_id = child;
    slung_load::toMessage(state->position, t.transform.translation);
    slung_load::toMessage(state->attitude, t.transform.rotation);
  };
  for (int i = 0; i < kAircraft; ++i) {
    add("aircraft" + std::to_string(i + 1), aircraft[i]);
  }
  add("ball", ball);
  if (!out.transforms.empty()) {
    tf.send(out);
  }
}

void CatchView::sendNet(const hypha::CycleTime& time)
{
  const play_catch_msgs::Net& message = net.lastKnown();
  const int                   edges = message.edges;
  if (edges < 1 || edges > kEdgesMost || message.points.size() != static_cast<size_t>((edges + 1) * (edges + 2) / 2)) {
    HYPHA_LOG_WARN("Refused a net with {} points and {} edges along a side", message.points.size(), edges);
    return;
  }
  const std::array<int, kAircraft> corners{0, static_cast<int>(message.points.size()) - 1, edges};
  std::array<bool, kAircraft>      tied{};
  std::vector<Vec3>                line;
  for (const int k : threads(edges)) {
    const Vec3 point = slung_load::fromMessage(message.points[k]);
    line.push_back(point);
    const auto corner = static_cast<size_t>(std::ranges::find(corners, k) - corners.begin());
    if (corner < corners.size() && !tied[corner]) {
      if (const auto state = soundState(aircraft[corner])) {  // up the string and back
        line.push_back(state->position + state->attitude * setup_.aircraft.uav_hook);
        line.push_back(point);
      }
      tied[corner] = true;
    }
  }
  if (std::ranges::all_of(line, [](const Vec3& point) { return point.allFinite(); })) {
    net_lines.send(pathThrough(line, time.stamp));
  }
}

void CatchView::sendBall(const hypha::CycleTime& time)
{
  if (ball.fresh()) {
    if (const auto state = soundState(ball)) {
      trail_.push_back(state->position);
      if (static_cast<double>(trail_.size()) > kTrail * kRate) {
        trail_.pop_front();
      }
      trail.send(pathThrough(trail_, time.stamp));
    }
  }
  if (tracked.fresh()) {
    std::vector<Vec3> ahead;
    if (const auto seen = fromMessage(*tracked); seen && seen->meet) {
      Flight flight = seen->ball.ball;
      ahead.push_back(flight.position);
      for (int k = 0; k < kPredictionMost && (flight.velocity.z() > 0 || flight.position.z() > setup_.wait.z()); ++k) {
        flight.fly(setup_, kPredictionStep);
        ahead.push_back(flight.position);
      }
    }
    prediction.send(pathThrough(ahead, time.stamp));
  }
}

void CatchView::count()
{
  for (const play_catch_msgs::Score& one : score.samples()) {
    if (!one.within_reach) {
      continue;
    }
    ++throws_;
    caught_ += one.caught;
    returned_ += one.returned;
    std_msgs::String text;
    text.data = std::to_string(throws_) + " thrown, " + std::to_string(caught_) + " caught, " + std::to_string(returned_) + " thrown back to the kid";
    scoreboard.send(text);
  }
}

}  // namespace play_catch
