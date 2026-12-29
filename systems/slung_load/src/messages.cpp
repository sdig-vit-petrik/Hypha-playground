#include "slung_load/messages.h"

namespace slung_load {

slung_load_msgs::FormationState toMessage(const State& x, const Outside& outside)
{
  slung_load_msgs::FormationState message;
  message.header.frame_id = "world";
  toMessage(part(x, at::position), message.pose.position);
  toMessage(attitude(x), message.pose.orientation);
  toMessage(part(x, at::velocity), message.twist.linear);
  toMessage(part(x, at::body_rate), message.twist.angular);
  message.load_mass = outside.load_mass;
  toMessage(outside.wind, message.wind);
  for (int i = 0; i < kUavs; ++i) {
    toMessage(part(x, at::cable(i)), message.cable_direction[i]);
    toMessage(part(x, at::cable_rate(i)), message.cable_rate[i]);
    message.tension[i] = x[at::tension(i)];
  }
  return message;
}

State fromMessage(const slung_load_msgs::FormationState& message)
{
  State                    x = State::Zero();
  const Eigen::Quaterniond q = fromMessage(message.pose.orientation);
  x.segment<3>(at::position) = fromMessage(message.pose.position);
  x.segment<4>(at::attitude) << q.w(), q.vec();
  x.segment<3>(at::velocity) = fromMessage(message.twist.linear);
  x.segment<3>(at::body_rate) = fromMessage(message.twist.angular);
  for (int i = 0; i < kUavs; ++i) {
    x.segment<3>(at::cable(i)) = fromMessage(message.cable_direction[i]);
    x.segment<3>(at::cable_rate(i)) = fromMessage(message.cable_rate[i]);
    x[at::tension(i)] = message.tension[i];
  }
  return x;
}

Outside outsideOf(const slung_load_msgs::FormationState& message)
{
  return {message.load_mass, fromMessage(message.wind)};
}

std::map<std::string, Plan> loadPlans()
{
  std::map<std::string, Plan> plans;
  for (const hypha::ConfigView entry : hypha::config().list("plans")) {
    const std::string name = entry.required<std::string>("name", hypha::constraints::nonempty());
    try {
      if (!plans.emplace(name, Plan::load(entry.path("file"))).second) {
        throw hypha::ConfigError("two of the plans have the name '" + name + "'");
      }
    } catch (const hypha::ConfigError&) {
      throw;
    } catch (const std::exception& error) {
      throw hypha::ConfigError(error.what());
    }
  }
  return plans;
}

}  // namespace slung_load
