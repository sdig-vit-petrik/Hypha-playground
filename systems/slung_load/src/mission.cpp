#include "slung_load/mission.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>

HYPHA_LOG_MODULE_INIT("slung_load_mission")

namespace slung_load {

namespace constraints = hypha::constraints;

namespace {
constexpr double kJoined = 0.05;  // m
constexpr double kLast = 0.5;     // s before its start a plan can still be taken back: all have to hear it in time
}

Mission::Mission()
  : plans_(loadPlans()),
    lead_s_(hypha::config().required<double>("lead_s", constraints::positive())),
    repeat_(hypha::config().required<bool>("repeat"))
{
  for (const hypha::ConfigView entry : hypha::config().list("steps")) {
    Step step{entry.optional<std::string>("plan", ""), entry.optional<double>("hover_s", 0.0, constraints::nonNegative())};
    if (step.plan.empty() == (step.hover_s == 0.0)) {
      throw hypha::ConfigError("slung_load_mission: a step has either a plan or hover_s");
    }
    if (!step.plan.empty() && !plans_.contains(step.plan)) {
      throw hypha::ConfigError("slung_load_mission: a step names the plan '" + step.plan + "', which is not in [[plans]]");
    }
    steps_.push_back(step);
  }
  const auto first = std::ranges::find_if(steps_, [](const Step& step) { return !step.plan.empty(); });
  if (first == steps_.end()) {
    throw hypha::ConfigError("slung_load_mission: no step has a plan");
  }
  // the reference must not jump: each plan starts where the one before it ended
  const Plan* before = nullptr;
  const auto  join = [&](const Step& step) {
    if (step.plan.empty()) {
      return;
    }
    const Plan& plan = plans_.at(step.plan);
    if (before != nullptr) {
      const double jump = (part(plan.state(0), at::position) - part(before->state(before->duration()), at::position)).norm();
      if (jump > kJoined) {
        throw hypha::ConfigError("slung_load_mission: the plan '" + step.plan + "' starts " + std::to_string(jump) +
                                 " m from where the one before it ends");
      }
    }
    before = &plan;
  };
  std::ranges::for_each(steps_, join);
  if (repeat_) {
    join(*first);
  }
  this->setRate(hypha::Hz(10.0));
  toMessage(part(plans_.at(first->plan).state(0), at::position), order_.hover);
}

bool Mission::ready() const
{
  return health.usable() && health->ready;
}

void Mission::begin(double now)
{
  const Step& step = steps_[*current_];
  begun_ = true;
  order_.plan = step.plan;
  if (step.plan.empty()) {
    until_ = now + step.hover_s;
    HYPHA_LOG_INFO("Hover for {} s", step.hover_s);
    return;
  }
  if (!this->ready()) {
    order_.plan.clear();  // on hovering, and at the next step again
    until_ = now;
    begun_ = false;
    return;
  }
  // the MPC looks 2 s ahead: it has to know of the plan before that starts
  const Plan&  plan = plans_.at(step.plan);
  const double start = now + lead_s_;
  order_.start = hypha::toRosTime(hypha::Time::fromSeconds(start));
  until_ = start + plan.duration();
  toMessage(part(plan.state(plan.duration()), at::position), order_.hover);  // for the hover after it
  HYPHA_LOG_INFO("The plan '{}' starts in {} s", step.plan, lead_s_);
}

hypha::State Mission::step(const hypha::CycleTime& time)
{
  const double now = time.now.seconds();
  if (!current_) {
    if (airborne.has() && airborne.lastKnown().data) {
      current_ = 0;
      this->begin(now);
    }
  } else if (*current_ == steps_.size()) {
    // all is flown
  } else if (!order_.plan.empty() && now < seconds(order_.start) - kLast && !this->ready()) {
    HYPHA_LOG_WARN("The plan '{}' is taken back", order_.plan);
    toMessage(part(plans_.at(order_.plan).state(0), at::position), order_.hover);
    this->begin(now);
  } else if (!begun_) {
    this->begin(now);
  } else if (now >= until_) {
    ++*current_;
    if (*current_ == steps_.size() && repeat_) {
      current_ = 0;
    }
    if (*current_ < steps_.size()) {
      this->begin(now);
    } else {
      order_.plan.clear();
      std_msgs::Bool message;
      message.data = true;
      done.send(message);
      HYPHA_LOG_INFO("All is flown");
    }
  }
  order_.header.stamp = time.stamp;
  maneuver.send(order_);
  return hypha::ready();
}

}  // namespace slung_load
