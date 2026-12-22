#include "slung_load/mission.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>

HYPHA_LOG_MODULE_INIT("slung_load_mission")

namespace slung_load {

namespace constraints = hypha::constraints;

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
  this->setRate(hypha::Hz(10.0));
  toMessage(part(plans_.at(first->plan).state(0), at::position), order_.hover);
}

void Mission::begin(double now)
{
  const Step& step = steps_[*current_];
  order_.plan = step.plan;
  if (step.plan.empty()) {
    until_ = now + step.hover_s;
    HYPHA_LOG_INFO("Hover for {} s", step.hover_s);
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

void Mission::step(const hypha::CycleTime& time)
{
  const double now = time.now.seconds();
  if (!current_) {
    if (airborne.has() && airborne.lastKnown().data) {
      current_ = 0;
      this->begin(now);
    }
  } else if (*current_ < steps_.size() && now >= until_) {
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
}

}  // namespace slung_load
