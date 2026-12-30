#include "slung_load/load_shape.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace slung_load {

namespace {

using Vec2 = Eigen::Vector2d;

double areaOf(const std::vector<Vec2>& outline)
{
  double twice = 0;
  for (size_t i = 0; i < outline.size(); ++i) {
    const Vec2 &a = outline[i], &b = outline[(i + 1) % outline.size()];
    twice += a.x() * b.y() - a.y() * b.x();
  }
  return twice / 2;
}

constexpr double kPatch = 0.25;  // m, at most: a jet is some 0.3 m wide where it meets the load

int parts(double length)
{
  return std::max(1, static_cast<int>(std::ceil(length / kPatch - 1e-9)));
}

}  // namespace

LoadShape::LoadShape(std::vector<Vec2> outline, double low, double high, std::vector<Leg> legs)
  : outline_(std::move(outline)), low_(low), high_(high), legs_(std::move(legs))
{
  if (outline_.size() < 3 || !(areaOf(outline_) > 0) || !(low < high)) {
    throw std::invalid_argument("a load's outline goes round it against the clock, and it has some thickness");
  }
  for (const Vec2& point : outline_) {
    corners_.emplace_back(point.x(), point.y(), low), corners_.emplace_back(point.x(), point.y(), high);
  }
  for (const Leg& leg : legs_) {
    corners_.push_back(leg.to);
  }
  least_ = most_ = corners_[0];
  for (const Vec3& corner : corners_) {
    least_ = least_.cwiseMin(corner), most_ = most_.cwiseMax(corner);
  }
  for (const Leg& leg : legs_) {
    for (const Vec3& end : {leg.from, leg.to}) {
      least_ = least_.cwiseMin(Vec3(end.array() - leg.radius)), most_ = most_.cwiseMax(Vec3(end.array() + leg.radius));
    }
  }
}

double LoadShape::near(const Vec3& point, double most) const
{
  const double away = (least_ - point).cwiseMax(point - most_).cwiseMax(0.0).norm();
  return away >= most ? most : std::min(most, this->distance(point));
}

LoadShape LoadShape::box(const Vec3& size)
{
  const Vec3 h = size / 2;
  return {{{h.x(), -h.y()}, {h.x(), h.y()}, {-h.x(), h.y()}, {-h.x(), -h.y()}}, -h.z(), h.z()};
}

LoadShape LoadShape::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  const auto              load = file.view("load");
  try {
    if (const auto size = load.optional<std::array<double, 3>>("size")) {
      return box({(*size)[0], (*size)[1], (*size)[2]});
    }
    const auto        shape = file.view("load.shape");
    const Eigen::Rotation2Dd turn(-load.optional<double>("turned_deg").value_or(0.0) * std::numbers::pi / 180);
    std::vector<Vec2> outline;
    for (const hypha::ConfigView point : shape.list("outline")) {
      const auto at = point.required<std::array<double, 2>>("at");
      outline.push_back(turn * Vec2(at[0], at[1]));
    }
    const double     low = shape.required<double>("low"), high = shape.required<double>("high");
    std::vector<Leg> legs;
    for (const hypha::ConfigView leg : shape.list("legs")) {
      const auto at = leg.required<std::array<double, 2>>("at");
      const Vec2 p = turn * Vec2(at[0], at[1]);
      legs.push_back({Vec3(p.x(), p.y(), low), Vec3(p.x(), p.y(), leg.required<double>("foot")), leg.required<double>("radius")});
    }
    return {std::move(outline), low, high, std::move(legs)};
  } catch (const std::invalid_argument& error) {
    throw hypha::ConfigError(path + ": [load]: " + error.what());
  }
}

double besideOutline(const std::vector<Vec2>& outline, const Vec2& point)
{
  double least = 1e18;
  bool   inside = false;
  for (size_t i = 0; i < outline.size(); ++i) {
    const Vec2 & a = outline[i], &b = outline[(i + 1) % outline.size()], side = b - a;
    const double part = std::clamp((point - a).dot(side) / side.squaredNorm(), 0.0, 1.0);
    least = std::min(least, (point - a - part * side).squaredNorm());
    if ((a.y() > point.y()) != (b.y() > point.y()) && point.x() < a.x() + (point.y() - a.y()) / side.y() * side.x()) {
      inside = !inside;
    }
  }
  return inside ? -std::sqrt(least) : std::sqrt(least);
}

std::vector<Vec2> LoadShape::shadow(const Vec3& position, const Eigen::Quaterniond& attitude) const
{
  std::vector<Vec2> all;
  for (const Vec3& corner : corners_) {
    all.emplace_back((position + attitude * corner).head<2>());
  }
  std::ranges::sort(all, [](const Vec2& a, const Vec2& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
  std::vector<Vec2> hull;
  for (int side = 0; side < 2; ++side) {  // the lower half from left to right, then the upper one back
    const size_t from = hull.size();
    for (const Vec2& point : all) {
      while (hull.size() >= from + 2) {
        const Vec2 a = hull.back() - hull[hull.size() - 2], b = point - hull.back();
        if (a.x() * b.y() - a.y() * b.x() > 0) {
          break;
        }
        hull.pop_back();
      }
      hull.push_back(point);
    }
    hull.pop_back();  // where the other half begins
    std::ranges::reverse(all);
  }
  return hull;
}

double LoadShape::distance(const Vec3& point) const
{
  const double aside = besideOutline(outline_, point.head<2>()), above = std::max(low_ - point.z(), point.z() - high_);
  double       least = std::hypot(std::max(aside, 0.0), std::max(above, 0.0)) + std::min(std::max(aside, above), 0.0);
  for (const Leg& leg : legs_) {
    const Vec3   along = leg.to - leg.from;
    const double part = std::clamp((point - leg.from).dot(along) / along.squaredNorm(), 0.0, 1.0);
    least = std::min(least, (point - leg.from - part * along).norm() - leg.radius);
  }
  return least;
}

std::vector<LoadShape::Patch> LoadShape::patches() const
{
  std::vector<Patch> all;
  Vec2               least = outline_[0], most = outline_[0];
  for (const Vec2& point : outline_) {
    least = least.cwiseMin(point), most = most.cwiseMax(point);
  }
  // top and bottom: tiles whose middle is on the body, that share its area
  std::vector<Vec2> tiles;
  const Vec2        size = most - least;
  const int         nx = parts(size.x()), ny = parts(size.y());
  for (int i = 0; i < nx; ++i) {
    for (int j = 0; j < ny; ++j) {
      const Vec2 at = least + Vec2((i + 0.5) / nx * size.x(), (j + 0.5) / ny * size.y());
      if (besideOutline(outline_, at) < 0) {
        tiles.push_back(at);
      }
    }
  }
  const double each = areaOf(outline_) / static_cast<double>(tiles.size());
  for (const Vec2& at : tiles) {
    all.push_back({Vec3(at.x(), at.y(), high_), Vec3::UnitZ(), each}), all.push_back({Vec3(at.x(), at.y(), low_), -Vec3::UnitZ(), each});
  }
  const int rows = parts(high_ - low_);
  for (size_t i = 0; i < outline_.size(); ++i) {
    const Vec2 &a = outline_[i], &b = outline_[(i + 1) % outline_.size()];
    const Vec2  side = b - a, out = Vec2(side.y(), -side.x()).normalized();
    const int   n = parts(side.norm());
    for (int k = 0; k < n; ++k) {
      for (int r = 0; r < rows; ++r) {
        const Vec2 at = a + (k + 0.5) / n * side;
        all.push_back({Vec3(at.x(), at.y(), low_ + (r + 0.5) / rows * (high_ - low_)), Vec3(out.x(), out.y(), 0), side.norm() * (high_ - low_) / (n * rows)});
      }
    }
  }
  for (const Leg& leg : legs_) {  // from each of four sides a strip as wide as the leg
    const Vec3   along = leg.to - leg.from, u = along.unitOrthogonal(), w = along.normalized().cross(u);
    const int    n = parts(along.norm());
    for (int k = 0; k < n; ++k) {
      for (const Vec3& normal : {u, Vec3(-u), w, Vec3(-w)}) {
        all.push_back({leg.from + (k + 0.5) / n * along + leg.radius * normal, normal, 2 * leg.radius * along.norm() / n});
      }
    }
  }
  return all;
}

Eigen::Vector2d LoadShape::reach(const Eigen::Quaterniond& attitude, const Vec3& axis) const
{
  const Vec3      seen = attitude.conjugate() * axis;
  Eigen::Vector2d all(1e18, -1e18);
  for (const Vec3& corner : corners_) {
    all[0] = std::min(all[0], seen.dot(corner)), all[1] = std::max(all[1], seen.dot(corner));
  }
  return all;
}

}  // namespace slung_load
