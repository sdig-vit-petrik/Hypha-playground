// The rules of request and reply on two topics (inc/request_reply/request_reply.h), and the example of it: Switch,
// a server of std_srvs/SetBool, and a client of it. The step harness checks the rules of either end; the bus checks
// that Hypha takes the envelopes as messages (their definition and MD5) and that silence_ms keeps an old call out.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include <std_srvs/SetBool.h>

#include "request_reply/request_reply.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

namespace {

using namespace hypha::literals;
using SetBool = std_srvs::SetBool;
using Call = request_reply::Call<SetBool>;
using Reply = request_reply::Reply<SetBool>;

/// The example server: a switch that its calls set.
class Switch : public hypha::CycleNode
{
  public:
    request_reply::Server<SetBool> enable{*this, "enable"};
    bool                           on = false;
    int                            runs = 0;

    hypha::State step(const hypha::CycleTime&) override
    {
        for (auto& request : this->enable.requests()) {
            this->on = request->data;
            ++this->runs;
            SetBool::Response response;
            response.success = true;
            response.message = this->on ? "on" : "off";
            request.reply(response);
        }
        return hypha::ready();
    }
};

/// The example client: one call, and the reply it takes.
struct Caller
{
    request_reply::Client<SetBool>* client;
    std::optional<uint64_t>*        id;
    std::optional<Reply>*           answer;

    hypha::State operator()(const hypha::CycleTime&) const
    {
        if (!this->id->has_value()) {
            SetBool::Request request;
            request.data = true;
            *this->id = this->client->call(request);
            return hypha::ready();
        }
        if (auto reply = this->client->reply(**this->id)) {
            *this->answer = std::move(reply);
        }
        return hypha::ready();
    }
};

hypha::CycleTime stepAt(int64_t milliseconds)
{
    hypha::CycleTime time;
    time.now = hypha::Time::fromNanos(milliseconds * 1'000'000);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

Call callOf(uint64_t id, bool data)
{
    Call call;
    call.id = id;
    call.request.data = data;
    return call;
}

Reply replyOf(uint64_t id, const char* message)
{
    Reply reply;
    reply.id = id;
    reply.response.success = true;
    reply.response.message = message;
    return reply;
}

}  // namespace

// The envelopes have the identity ROS gives a .msg of their lines: the MD5 of the halves is ROS's, and the MD5 of
// `uint64 id` and the request (or `uint64 id`, `string error` and the response) is computed as ROS computes it.
TEST(RequestReplyMessages, HaveTheIdentityOfTheirRosDefinition)
{
    EXPECT_EQ(request_reply::detail::md5Hex(""), "d41d8cd98f00b204e9800998ecf8427e");
    EXPECT_EQ(request_reply::detail::md5Hex("bool data"), ros::message_traits::MD5Sum<SetBool::Request>::value());
    EXPECT_STREQ(ros::message_traits::MD5Sum<Call>::value(), "6a1ce3a38c459a372d86ac547033b603");
    EXPECT_STREQ(ros::message_traits::MD5Sum<Reply>::value(), "37b5b22156628531330fc8793ef19ab2");
    EXPECT_STREQ(ros::message_traits::DataType<Call>::value(), "std_srvs/SetBoolCall");
    EXPECT_STREQ(
        ros::message_traits::Definition<Call>::value(),
        "uint64 id\nstd_srvs/SetBoolRequest request\n"
        "================================================================================\n"
        "MSG: std_srvs/SetBoolRequest\nbool data");

    Reply reply = replyOf(9, "on");
    reply.error = "";
    Reply decoded;
    const std::vector<uint8_t> bytes = hypha::codec::encode(reply);
    ASSERT_TRUE(hypha::codec::decode(bytes.data(), bytes.size(), decoded));
    EXPECT_EQ(decoded.id, 9U);
    EXPECT_EQ(decoded.response.message, "on");
}

class RequestReplyStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(REQUEST_REPLY_TEST_CONFIG);
        this->server = std::make_unique<Switch>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->server);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->server.reset();
        this->configuration.reset();
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<Switch>                      server;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

// A server answers a call with its id, and drops a call whose id it took before: a retry never runs twice.
TEST_F(RequestReplyStep, AServerAnswersAnIdOnceAndDropsARetry)
{
    this->harness->set(this->server->enable.input, {callOf(7, true)});
    this->harness->step(*this->server, stepAt(1000));
    ASSERT_EQ(this->harness->sent(this->server->enable.output).size(), 1U);
    const Reply first = this->harness->sent(this->server->enable.output).front();
    EXPECT_EQ(first.id, 7U);
    EXPECT_TRUE(first.ok());
    EXPECT_EQ(first.response.message, "on");

    // the retry of 7 (as a client sends it when the reply was lost) is dropped; 8 is a new call
    this->harness->set(this->server->enable.input, {callOf(7, false), callOf(8, false)});
    this->harness->step(*this->server, stepAt(1010));
    ASSERT_EQ(this->harness->sent(this->server->enable.output).size(), 1U);
    EXPECT_EQ(this->harness->sent(this->server->enable.output).front().id, 8U);
    EXPECT_EQ(this->server->runs, 2);
    EXPECT_EQ(this->server->enable.repeats(), 1U);
}

// An old call is not used: the input judges each call by its age, as a capture does.
TEST_F(RequestReplyStep, AServerDoesNotRunACallOlderThanSilenceMs)
{
    this->harness->deliver(this->server->enable.input, {callOf(3, true)}, hypha::Time::fromNanos(1000 * 1'000'000LL));
    this->harness->step(*this->server, stepAt(1500));   // 500 ms after it was sent; silence_ms is 100
    EXPECT_TRUE(this->harness->sent(this->server->enable.output).empty());
    EXPECT_EQ(this->server->runs, 0);
}

// A request input without a silence limit is refused: an old command could run again.
TEST(RequestReplyUntimed, AServerWithoutSilenceMsFailsItsStep)
{
    const hypha::ConfigContext   configuration(REQUEST_REPLY_UNTIMED_CONFIG);
    Switch                       server;
    hypha::testing::StepHarness harness{server};
    EXPECT_ANY_THROW(harness.step(server, stepAt(1000)));
    EXPECT_EQ(server.runs, 0);
}

// A client takes the first reply for its id, and logs and counts any other one, in the same step or a later one.
TEST(RequestReplyClient, TakesTheFirstReplyForItsIdAndLogsAnyOther)
{
    const hypha::ConfigContext      configuration(REQUEST_REPLY_TEST_CONFIG);
    hypha::Cycle                    cycle("caller");
    request_reply::Client<SetBool> client{cycle, "client"};
    std::optional<uint64_t>         id;
    std::optional<Reply>            answer;
    hypha::testing::StepHarness     harness{cycle};
    const Caller                    caller{&client, &id, &answer};

    harness.step(caller, stepAt(1000));
    ASSERT_TRUE(id.has_value());
    ASSERT_EQ(harness.sent(client.output).size(), 1U);
    EXPECT_EQ(harness.sent(client.output).front().id, *id);

    // another client's reply is not ours; of the two for our id the first counts
    harness.set(client.input, {replyOf(*id + 1, "theirs"), replyOf(*id, "first"), replyOf(*id, "second")});
    harness.step(caller, stepAt(1010));
    ASSERT_TRUE(answer.has_value());
    EXPECT_EQ(answer->response.message, "first");
    EXPECT_EQ(client.duplicates(), 1U);

    harness.set(client.input, {replyOf(*id, "late")});
    harness.step(caller, stepAt(1020));
    EXPECT_EQ(answer->response.message, "first");
    EXPECT_EQ(client.duplicates(), 2U);
}

// A client remembers the last kRememberedIds answered ids: a late reply for one of them is a duplicate, and the
// oldest falls out, so the set stays bounded however long the client runs.
TEST(RequestReplyClient, RemembersTheLastAnsweredIdsOnly)
{
    request_reply::detail::RecentIds ids;
    for (uint64_t id = 1; id <= request_reply::kRememberedIds; ++id) {
        ASSERT_TRUE(ids.insert(id));
    }
    EXPECT_FALSE(ids.insert(1));   // still remembered
    EXPECT_TRUE(ids.insert(request_reply::kRememberedIds + 1));
    EXPECT_FALSE(ids.contains(1));  // the oldest is out
    EXPECT_TRUE(ids.contains(2));
    EXPECT_TRUE(ids.contains(request_reply::kRememberedIds + 1));

    // through a client: after kRememberedIds more answered calls, a late reply to the first is no longer known
    const hypha::ConfigContext      configuration(REQUEST_REPLY_TEST_CONFIG);
    hypha::Cycle                    cycle("caller");
    request_reply::Client<SetBool> client{cycle, "client"};
    hypha::testing::StepHarness     harness{cycle};
    std::vector<uint64_t>           sent;
    int64_t                         at = 1000;
    const auto callAndAnswer = [&] {
        harness.step([&](const hypha::CycleTime&) { sent.push_back(client.call({})); return hypha::ready(); }, stepAt(at++));
        harness.set(client.input, {replyOf(sent.back(), "ok")});
        harness.step([&](const hypha::CycleTime&) { EXPECT_TRUE(client.reply(sent.back()).has_value()); return hypha::ready(); }, stepAt(at++));
    };
    for (size_t call = 0; call <= request_reply::kRememberedIds; ++call) {
        callAndAnswer();
    }
    harness.set(client.input, {replyOf(sent.front(), "late"), replyOf(sent.back(), "late")});
    harness.step([&](const hypha::CycleTime&) { static_cast<void>(client.reply(0)); return hypha::ready(); }, stepAt(at++));
    EXPECT_EQ(client.duplicates(), 1U);   // only the last one is still remembered
}

// On the bus: Hypha takes the envelopes (their definition matches their MD5), and a call is answered.
TEST(RequestReplyBus, ACallIsAnsweredOverTheBus)
{
    hypha::Node node("request_reply_bus", REQUEST_REPLY_TEST_CONFIG);
    Switch      server;
    const auto  started = server.start(node);
    ASSERT_TRUE(started.has_value()) << started.error();

    hypha::Cycle                    cycle("caller");
    request_reply::Client<SetBool> client{cycle, "client"};
    std::optional<uint64_t>         id;
    std::optional<Reply>            answer;
    cycle.setRate(hypha::Hz(100.0));
    const auto calling = cycle.start(node, Caller{&client, &id, &answer});
    ASSERT_TRUE(calling.has_value()) << calling.error();

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!answer.has_value() && std::chrono::steady_clock::now() < end) {
        ASSERT_TRUE(node.runFor(1_ms).ok());
    }
    ASSERT_TRUE(answer.has_value());
    EXPECT_TRUE(answer->ok());
    EXPECT_TRUE(answer->response.success);
    EXPECT_TRUE(server.on);
    EXPECT_EQ(server.runs, 1);
}

// On the bus: a call latched before the server started (as `hypha topic pub` sends one) and older than silence_ms
// reaches the server's input and is refused by its age, counted in age_rejections_total; the switch never runs it.
TEST(RequestReplyBus, AServerThatStartsLaterRefusesAnOldLatchedCall)
{
    hypha::Node node("request_reply_age", REQUEST_REPLY_TEST_CONFIG);
    auto        publisher = node.advertise<Call>(hypha::Topic{"/switch/enable/request"}, hypha::latched);
    ASSERT_TRUE(publisher.publish(callOf(42, true)));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));   // three times silence_ms: the call is old

    Switch     server;
    const auto started = server.start(node);
    ASSERT_TRUE(started.has_value()) << started.error();

    uint64_t   rejected = 0;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (rejected == 0 && std::chrono::steady_clock::now() < end) {
        ASSERT_TRUE(node.runFor(1_ms).ok());
        const auto health = server.enable.input.state();
        ASSERT_TRUE(health.has_value());
        rejected = health->ageRejections;
    }
    EXPECT_EQ(rejected, 1U);
    EXPECT_EQ(server.runs, 0);
    EXPECT_FALSE(server.on);
}
