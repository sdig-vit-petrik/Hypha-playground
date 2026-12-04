#pragma once

// A server and a client on a hypha::testing::StepHarness.
//
// A call to a server, and the probe of its answer: request() delivers the call for the next step, and the probe reads
// the reply from what the server's output sent.
//
//   auto probe = request_reply::testing::request(harness, node.pause, request);
//   harness.step(node, time);
//   ASSERT_TRUE(probe.replied()) << probe.describe();
//
// The calls of a client: calls() is what the last step sent, and answer() replies to the newest call for the next step.

#include <hypha/testing.h>

#include "request_reply/request_reply.h"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace request_reply::testing {

template <typename Srv>
class Probe
{
  public:
    Probe(const hypha::testing::StepHarness& harness, const hypha::Output<Reply<Srv>>& output, uint64_t id)
        : harness_(&harness), output_(&output), id_(id)
    {
    }

    uint64_t id() const { return this->id_; }

    /// The first reply the server sent for the call, in any step since.
    std::optional<Reply<Srv>> answer() const
    {
        for (const auto& sent : this->harness_->allSent(*this->output_)) {
            if (sent.message.id == this->id_) {
                return sent.message;
            }
        }
        return std::nullopt;
    }

    bool replied() const
    {
        const auto reply = this->answer();
        return reply.has_value() && reply->ok();
    }

    bool refused() const
    {
        const auto reply = this->answer();
        return reply.has_value() && !reply->ok();
    }

    /// @throws std::logic_error when the call was not replied to.
    typename Srv::Response response() const
    {
        const auto reply = this->answer();
        if (!reply.has_value() || !reply->ok()) {
            throw std::logic_error("request_reply: call " + std::to_string(this->id_) + " has no response: " + this->describe());
        }
        return reply->response;
    }

    std::string describe() const
    {
        const auto reply = this->answer();
        if (!reply.has_value()) {
            return "unanswered";
        }
        return reply->ok() ? std::string("replied") : "refused: " + reply->error;
    }

  private:
    const hypha::testing::StepHarness* harness_;
    const hypha::Output<Reply<Srv>>*   output_;
    uint64_t                           id_;
};

/// Delivers @p request to @p server for the next step, with an id of its own.
template <typename Srv>
Probe<Srv> request(hypha::testing::StepHarness& harness, Server<Srv>& server, const typename Srv::Request& request)
{
    static uint64_t next = 1;
    const uint64_t  id = next++;
    harness.set(server.input, {Call<Srv>{id, request}});
    return Probe<Srv>(harness, server.output, id);
}

/// The calls @p client sent in the last step.
template <typename Srv>
std::vector<Call<Srv>> calls(const hypha::testing::StepHarness& harness, const Client<Srv>& client)
{
    return harness.sent(client.output);
}

/// Replies to the newest call of @p client with @p response, or refuses it with @p error, for the next step.
/// @throws std::logic_error when the client has sent no call.
template <typename Srv>
void answer(hypha::testing::StepHarness& harness, Client<Srv>& client, const typename Srv::Response& response, std::string error = {})
{
    const auto sent = harness.allSent(client.output);
    if (sent.empty()) {
        throw std::logic_error("request_reply: answer() before the client sent a call");
    }
    harness.set(client.input, {Reply<Srv>{sent.back().message.id, std::move(error), response}});
}

}  // namespace request_reply::testing
