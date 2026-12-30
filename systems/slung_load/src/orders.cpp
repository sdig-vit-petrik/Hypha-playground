#include "slung_load/orders.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <utility>

HYPHA_LOG_MODULE_INIT("orders")

namespace slung_load {

namespace {

constexpr double kSame = 0.05;   // m
constexpr double kNear = 1.0;    // m, of the load from the first order
constexpr double kAhead = 60.0;  // s, that a start may be: beyond it, it is of another clock

Vec3 loadOf(const Plan& plan, double time)
{
  return part(plan.state(time), at::position);
}

}  // namespace

bool Orders::asPlanned(slung_load_msgs::Maneuver& order, double now) const
{
  const Vec3 hover = fromMessage(order.hover);
  const auto begins = [&](const Plan& plan) { return (loadOf(plan, 0) - hover).norm() < kSame; };
  order.start = {};
  if (plan_) {
    if (now < start_ && begins(*plan_)) {
      order.plan = name_;
      return start_ < kNever;  // it is taken back
    }
    if ((loadOf(*plan_, plan_->duration()) - hover).norm() < kSame) {
      return false;  // it hovers there once the plan is flown
    }
  }
  const auto next = std::ranges::find_if(plans_, [&](const auto& plan) { return begins(plan.second); });
  if (next != plans_.end()) {
    order.plan = next->first;
  }
  return true;  // without a plan it is refused
}

bool Orders::hear(const slung_load_msgs::Maneuver& heard, double now, const std::optional<Vec3>& load)
{
  slung_load_msgs::Maneuver order = heard;
  const bool                before = hover_ == Hover::as_planned && order.plan.empty() && fromMessage(order.hover).allFinite();
  if (before && !this->asPlanned(order, now)) {
    refused_ = false;
    return false;
  }
  const Vec3   hover = fromMessage(order.hover);
  const double start = before ? kNever : seconds(order.start);
  const auto   known = plans_.find(order.plan);
  const bool   is_hover = order.plan.empty();
  if (is_hover ? before || !hover.allFinite() : known == plans_.end() || !(before || start < now + kAhead)) {
    if (!std::exchange(refused_, true)) {
      HYPHA_LOG_ERROR("Refused an order: '{}' is no plan, starts on another day, or hovers nowhere", order.plan);
    }
    return false;
  }
  if (plan_ && order.plan == name_ && (is_hover ? (hover - loadOf(*plan_, 0)).norm() < 1e-6 : start == start_)) {
    refused_ = false;
    return false;
  }
  Plan next = is_hover ? Plan::hover(vehicle_, hover) : known->second;
  if (!plan_ && load && !((loadOf(next, now - start) - *load).norm() < kNear)) {
    if (!std::exchange(refused_, true)) {
      HYPHA_LOG_WARN("Refused the first order '{}': the load is somewhere else", order.plan);
    }
    return false;
  }
  if (plan_) {
    const bool begun = !name_.empty() && now > start_ && now < start_ + plan_->duration();
    if (begun || (loadOf(next, now - start) - loadOf(*plan_, now - start_)).norm() > kSame) {
      if (!std::exchange(refused_, true)) {
        HYPHA_LOG_WARN("Refused the order '{}': {}", order.plan, begun ? "a plan is being flown" : "it begins somewhere else");
      }
      return false;
    }
  }
  plan_ = std::move(next);
  start_ = start;
  name_ = order.plan;
  refused_ = false;
  return true;
}

}  // namespace slung_load
