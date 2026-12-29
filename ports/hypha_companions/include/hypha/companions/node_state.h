#pragma once

/// @file
/// What a node says of its inputs, and what a supervisor makes of what a node says.
///
/// Until 0.5.0 Hypha made the state of a node from its required inputs and its checks. Since 0.6.0
/// (Hypha #964) the state is what the step returns, and `~/state` has the inputs and the checks beside it.

#include <hypha/hypha.h>

#include <hypha_msgs/NodeCheck.h>
#include <hypha_msgs/NodeState.h>
#include <hypha_msgs/RequiredInput.h>

#include <algorithm>
#include <cstdint>
#include <format>
#include <string_view>

namespace hypha::companions {

/// @brief The state of a step that needs its inputs: ready, or what the first input that is not in
///        order makes of it. Waiting until its first sample, degraded when it is stale or stagnant.
///
///     return hypha::companions::stateOf(this->input, "cloud");
///     return hypha::companions::stateOf(this->raw, "raw cloud", this->obstacles, "obstacle cloud");
template <typename M, typename... Rest>
[[nodiscard]] State stateOf(const Input<M>& input, std::string_view what, const Rest&... rest)
{
    if (input.verdict() == InputVerdict::NeverArrived) {
        return waiting(std::format("no {} yet", what));
    }
    if (!input.usable()) {
        return degraded(std::format("the {} is stale", what));
    }
    if (input.stagnant()) {
        return degraded(std::format("the {} is stagnant", what));
    }
    if constexpr (sizeof...(rest) == 0) {
        return ready();
    } else {
        return stateOf(rest...);
    }
}

/// @brief What a supervisor takes the node for: the worst of the state that its step returned, its
///        required inputs and its checks, as a state of `hypha_msgs/NodeState`.
///
/// An input that is stale or stagnant and a check at ERROR or STALE are DEGRADED; an input that never
/// arrived and a check that was never set are WAITING. DEGRADED is worse than WAITING.
[[nodiscard]] inline uint8_t judged(const hypha_msgs::NodeState& node)
{
    using hypha_msgs::NodeCheck;
    using hypha_msgs::NodeState;
    using hypha_msgs::RequiredInput;
    const auto late = [](const RequiredInput& input) { return input.verdict == RequiredInput::STALE || input.stagnant; };
    const auto failed = [](const NodeCheck& check) { return check.level == NodeCheck::ERROR || check.level == NodeCheck::STALE; };
    const auto missing = [](const RequiredInput& input) { return input.verdict == RequiredInput::NEVER_ARRIVED; };
    const auto unset = [](const NodeCheck& check) { return check.level == NodeCheck::NOT_SET; };
    if (node.state == NodeState::DEGRADED || std::ranges::any_of(node.inputs, late) || std::ranges::any_of(node.checks, failed)) {
        return NodeState::DEGRADED;
    }
    if (node.state == NodeState::WAITING || std::ranges::any_of(node.inputs, missing) || std::ranges::any_of(node.checks, unset)) {
        return NodeState::WAITING;
    }
    return node.state;
}

}  // namespace hypha::companions
