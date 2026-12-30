#include "slung_load/plan.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace slung_load {

namespace {
constexpr double kConeAngle = 29.0 * std::numbers::pi / 180.0;
constexpr double kEdge = 1e-6;  // of a step: a time that is on a knot but for its rounding
}  // namespace

Plan Plan::load(const std::string& path)
{
  std::ifstream file(path);
  std::string   line;
  if (!std::getline(file, line) || !line.starts_with("t,px,py,pz,qw,")) {
    throw std::runtime_error("cannot read a plan from '" + path + "'");
  }
  Plan                plan;
  std::vector<double> times;
  while (std::getline(file, line)) {
    std::istringstream  cells(line);
    std::vector<double> row;
    for (std::string cell; std::getline(cells, cell, ',');) {
      row.push_back(std::stod(cell));
    }
    if (row.size() != 1 + kStates + kInputs || !std::ranges::all_of(row, [](double v) { return std::isfinite(v); })) {
      throw std::runtime_error(path + ": line " + std::to_string(times.size() + 2) + " is no knot of a plan");
    }
    times.push_back(row[0]);
    plan.x_.push_back(State::Map(row.data() + 1));
    plan.u_.push_back(Input::Map(row.data() + 1 + kStates));
  }
  if (times.size() < 2) {
    throw std::runtime_error(path + ": a plan has two knots at least");
  }
  plan.step_ = times[1] - times[0];
  for (size_t k = 0; k < times.size(); ++k) {
    if (plan.step_ <= 0 || std::abs(times[k] - times[0] - static_cast<double>(k) * plan.step_) > 1e-6) {
      throw std::runtime_error(path + ": the knots of a plan are a constant step apart");
    }
  }
  plan.u_.pop_back();  // the last knot has no step after it
  return plan;
}

Plan Plan::hover(const Vehicle& vehicle, const Vec3& load)
{
  State x = State::Zero();
  x.head<3>() = load;
  x[at::attitude] = 1.0;
  for (int i = 0; i < kUavs; ++i) {
    const Eigen::Vector2d outwards = vehicle.load_hooks[i].head<2>().normalized();
    x.segment<3>(at::cable(i)) << -std::sin(kConeAngle) * outwards, -std::cos(kConeAngle);
    x[at::tension(i)] = vehicle.load_mass * vehicle.gravity / 4 / std::cos(kConeAngle);
  }
  return still(x);
}

Plan Plan::still(const State& state, double duration)
{
  Plan plan;
  plan.step_ = duration;
  plan.x_ = {state, state};
  plan.u_ = {Input::Zero()};
  return plan;
}

State Plan::state(double time) const
{
  const double place = std::clamp(time / step_, 0.0, static_cast<double>(x_.size() - 1));
  const size_t k = std::min(static_cast<size_t>(place + kEdge), x_.size() - 2);
  const double part = std::clamp(place - static_cast<double>(k), 0.0, 1.0);
  return (1 - part) * x_[k] + part * x_[k + 1];
}

Input Plan::input(double time) const
{
  const double place = time / step_;
  if (place < -kEdge || place >= static_cast<double>(u_.size()) - kEdge) {
    return Input::Zero();
  }
  return u_[static_cast<size_t>(std::max(0.0, place + kEdge))];
}

}  // namespace slung_load
