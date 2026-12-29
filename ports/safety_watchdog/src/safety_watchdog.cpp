#include "safety_watchdog/safety_watchdog.h"

#include <hypha/companions/node_state.h>
#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <format>

HYPHA_LOG_MODULE_INIT("safety_watchdog")

namespace safety_watchdog {

namespace {
namespace constraints = hypha::constraints;

const char* nameOf(uint8_t state)
{
  switch (state) {
    case hypha_msgs::NodeState::READY:
      return "READY";
    case hypha_msgs::NodeState::WAITING:
      return "WAITING";
    case hypha_msgs::NodeState::DEGRADED:
      return "DEGRADED";
    default:
      return "an unknown state";
  }
}

double seconds(hypha::Duration d)
{
  return static_cast<double>(d.nanos()) * 1e-9;
}

// What the node says of itself, and its inputs that never arrived, are stale or are stagnant.
std::vector<std::string> reasonsOf(const std::string& said, const std::vector<hypha_msgs::RequiredInput>& inputs)
{
  std::vector<std::string> named;
  if (!said.empty()) {
    named.push_back(said);
  }
  for (const hypha_msgs::RequiredInput& input : inputs) {
    if (input.verdict == hypha_msgs::RequiredInput::NEVER_ARRIVED) {
      named.push_back("input " + input.topic + " never arrived");
    } else if (input.verdict == hypha_msgs::RequiredInput::STALE) {
      named.push_back("input " + input.topic + " stale");
    } else if (input.stagnant) {
      named.push_back("input " + input.topic + " stagnant");
    }
  }
  return named;
}

// `is <state>`, with what makes it so in brackets when there is anything to say.
std::string stateWith(const char* state, const std::vector<std::string>& reasons)
{
  std::string text = std::string("is ") + state;
  for (size_t i = 0; i < reasons.size(); ++i) {
    text += (i == 0 ? " (" : ", ") + reasons[i];
  }
  return reasons.empty() ? text : text + ")";
}
}  // namespace

SafetyWatchdog::SafetyWatchdog()
  : diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("safety_watchdog")))
{
  const hypha::ConfigView p = hypha::config();
  watch_ = p.optional<std::vector<std::string>>("watch").value_or(std::vector<std::string>{});
  lock_on_waiting_ = p.optional<bool>("lock_on_waiting", false);
  state_timeout_s_ = p.optional<double>("state_timeout_s", 3.0, constraints::range(0.1, 3600.0));
  startup_grace_s_ = p.optional<double>("startup_grace_s", 10.0, constraints::range(0.0, 3600.0));
  release_after_s_ = p.optional<double>("release_after_s", 2.0, constraints::range(0.0, 3600.0));
  registry_period_s_ = p.optional<double>("registry_period_s", 1.0, constraints::range(0.0, 3600.0));
  self_ = hypha::config("node").optional<std::string>("name", std::string("safety_watchdog"));

  if (watch_.empty()) {
    throw hypha::ConfigError("safety_watchdog: `watch` names no node: nothing to watch");
  }
  registry_ = [] { return hypha::listNodes(); };

  // a topic of its own for each node that must be there: a literal topic follows a publisher that starts later
  for (const std::string& node : watch_) {
    if (!ports_.emplace(node, nullptr).second) {
      throw hypha::ConfigError("safety_watchdog: the node '" + node + "' is in `watch` twice");
    }
    ports_[node] = std::make_unique<hypha::Arrivals<hypha_msgs::NodeState>>(
        *this, hypha::Topic{"/" + node + "/state"}, hypha::newestOnly, hypha::perStep(1), hypha::advisory, hypha::unsupervised);
  }

  diagnostic_updater_.setHardwareID("None");
  diagnostic_updater_.add("Watched nodes", this, &SafetyWatchdog::watchedNodesDiagnostics);

  this->setRate(hypha::Hz(p.optional<double>("rate_hz", 10.0, constraints::range(0.1, 1000.0))));
}

hypha::Arrivals<hypha_msgs::NodeState>* SafetyWatchdog::statePort(const std::string& node)
{
  const auto found = ports_.find(node);
  return found == ports_.end() ? nullptr : found->second.get();
}

void SafetyWatchdog::ingest(const hypha_msgs::NodeState& state, const hypha::CycleTime& time)
{
  if (state.node.empty() || state.node == self_) {
    return;
  }
  auto [position, inserted] = seen_.try_emplace(state.node);
  Seen& record = position->second;
  if (inserted) {
    record.first = time.now;
  }
  record.state = hypha::companions::judged(state);
  // what a node that is ready says (why it is idle) is no reason for a problem
  record.reason = state.state == hypha_msgs::NodeState::READY ? std::string{} : state.reason;
  record.last = time.now;
  record.checks = state.checks;
  record.inputs = state.inputs;
}

void SafetyWatchdog::pollRegistry(const hypha::CycleTime& time)
{
  if (registry_period_s_ <= 0.0 || (next_registry_poll_ && time.now < *next_registry_poll_)) {
    return;
  }
  next_registry_poll_ = time.now + hypha::Duration::fromSeconds(registry_period_s_);
  try {
    std::set<std::string> alive;
    for (const hypha::NodeInfo& node : registry_()) {
      if (node.alive) {
        alive.insert(node.name);
      }
    }
    alive_ = std::move(alive);
  } catch (const std::exception& error) {
    // no registry: the states alone judge
    HYPHA_LOG_WARN_THROTTLE(10.0, "The node registry cannot be read ({}): the states alone are judged", error.what());
    alive_.reset();
  }
}

std::optional<std::string> SafetyWatchdog::judge(const std::string& node, const hypha::CycleTime& time) const
{
  const auto found = seen_.find(node);
  if (found == seen_.end()) {
    // a node that has not reported: a problem once it had time to, or when the registry has no such node
    if (seconds(time.now - *started_) > startup_grace_s_) {
      return "has not reported in " + std::format("{:.1f}", startup_grace_s_) + " s";
    }
    return std::nullopt;
  }
  const Seen& record = found->second;
  const double silent = seconds(time.now - record.last);
  if (alive_ && alive_->count(node) == 0) {
    return "is not alive in the node registry";
  }
  if (silent > state_timeout_s_) {
    return std::format("has been silent for {:.1f} s", silent);
  }
  if (record.state == hypha_msgs::NodeState::DEGRADED) {
    std::vector<std::string> reasons = reasonsOf(record.reason, record.inputs);
    for (const hypha_msgs::NodeCheck& check : record.checks) {
      if (check.level == hypha_msgs::NodeCheck::ERROR || check.level == hypha_msgs::NodeCheck::STALE) {
        reasons.push_back(check.name + ": " + check.message);
        break;
      }
    }
    return stateWith("DEGRADED", reasons);
  }
  if (record.state == hypha_msgs::NodeState::WAITING && lock_on_waiting_) {
    return stateWith("WAITING", reasonsOf(record.reason, record.inputs));
  }
  return std::nullopt;
}

std::vector<std::string> SafetyWatchdog::findProblems(const hypha::CycleTime& time) const
{
  std::vector<std::string> problems;
  for (const std::string& node : watch_) {
    if (const auto why = judge(node, time)) {
      problems.push_back(node + " " + *why);
    }
  }
  return problems;
}

hypha::State SafetyWatchdog::step(const hypha::CycleTime& time)
{
  if (!started_) {
    started_ = time.now;
  }
  for (auto& [node, port] : ports_) {
    for (const hypha_msgs::NodeState& state : port->samples()) {
      // the topic is the node's: a state of another name on it is another node's, kept under its own
      ingest(state.node.empty() ? [&] { auto named = state; named.node = node; return named; }() : state, time);
    }
  }
  pollRegistry(time);

  problems_ = findProblems(time);
  const bool was_locked = locked_;
  if (!problems_.empty()) {
    healthy_since_.reset();
    locked_ = true;
  } else {
    if (!healthy_since_) {
      healthy_since_ = time.now;
    }
    if (locked_ && seconds(time.now - *healthy_since_) >= release_after_s_) {
      locked_ = false;
    }
  }
  if (locked_ != was_locked) {
    if (locked_) {
      HYPHA_LOG_ERROR("Locking: {}", problems_.empty() ? std::string("no node has been judged yet") : problems_.front());
    } else {
      HYPHA_LOG_INFO("Unlocking: every watched node is healthy");
    }
  }

  std_msgs::Bool message;
  message.data = locked_;
  lock.send(message);

  diagnostic_updater_.update(time.now);
  return hypha::ready();
}

void SafetyWatchdog::watchedNodesDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
  status.add("locked", locked_ ? "true" : "false");
  status.add("nodes seen", static_cast<int>(seen_.size()));
  for (const auto& [node, record] : seen_) {
    status.add(node, nameOf(record.state));
  }
  if (!problems_.empty()) {
    std::string text;
    for (const std::string& problem : problems_) {
      text += (text.empty() ? "" : "; ") + problem;
    }
    status.summary(diagnostic_msgs::DiagnosticStatus::ERROR, text);
  } else if (locked_) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "locked, until the nodes have been healthy for release_after_s");
  } else {
    status.summary(diagnostic_msgs::DiagnosticStatus::OK, "every watched node is healthy");
  }
}

}  // namespace safety_watchdog
