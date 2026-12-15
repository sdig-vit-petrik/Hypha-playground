#pragma once

// Request and reply on two topics: what a ROS service is here (Hypha #552, which removes Hypha's services).
//
// A call is Call<Srv>: an id and the ROS request as it is. Its answer is Reply<Srv>: the same id, an error (empty
// when the call was answered) and the ROS response as it is. Both are plain messages with a ROS definition and its
// MD5 (as a .msg of `uint64 id` and `<package>/<Name>Request request` would have), so the shell works on them:
//
//   hypha topic pub /ur5e_control/pause/request 'id = 1733312345' 'request.data = true'
//   hypha topic echo /ur5e_control/pause/reply
//
// A server is Server<Srv>, two ports of a cycle: the input `<name>_request` (Arrivals of Call<Srv>) and the output
// `<name>_reply` (Output of Reply<Srv>). A client is Client<Srv>: the output `<name>_request` and the input
// `<name>_reply`. The parameter file gives their topics:
//
//   [ports.inputs.pause_request]      # the server
//   topic = "~/pause/request"
//   silence_ms = 500
//   [ports.outputs.pause_reply]
//   topic = "~/pause/reply"
//
// The rules (the safety review of Hypha #552), which test/test_request_reply.cpp checks:
// - The request topic is never latched (a Client refuses the latched tag), and the server's input has a silence_ms
//   (requests() throws without one): a sample older than that is refused and counted in age_rejections_total, so a
//   server that starts again never runs an old command. `hypha topic pub` holds its message latched for 3 s; a
//   silence_ms below the time a server takes to start keeps that message out of a server that restarts.
// - A server takes an id once: a call with an id it has taken is dropped and logged, so a retry never runs a command
//   twice. It keeps the last kRememberedIds ids.
// - A client takes the first reply for its id and logs any other one.
// - The ids of a client start at a random value and count up, so two clients, or one that starts again, do not
//   share ids. From the shell, give each call an id of its own (`id = $(date +%s%N)`).
//
// The input of either end is advisory: a request topic is silent most of the time, which says nothing about the
// health of the node. A Node serves on its own cycle (pass *this); a second cycle of the process serves on a ServiceCycle.

#include <hypha/cycle_arrivals.h>
#include <hypha/cycle_output.h>
#include <hypha/cycle_runtime.h>
#include <hypha/options.h>
#include <hypha_log/hypha_log.h>
#include <ros/message_traits.h>
#include <ros/serialization.h>

#include <array>
#include <cstdint>
#include <deque>
#include <expected>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

namespace request_reply {

/// A call of the service Srv.
template <typename Srv>
struct Call
{
    uint64_t                id{};
    typename Srv::Request   request{};
};

/// The answer to the call of the same id: the response, or the reason the call was refused (error not empty).
template <typename Srv>
struct Reply
{
    uint64_t                id{};
    std::string             error{};
    typename Srv::Response  response{};

    bool ok() const { return this->error.empty(); }
};

/// The samples one step of a server or a client reads, and the replies it may send.
inline constexpr uint32_t kPerStep = 8;
/// The ids a server has taken, and a client has had a reply for, that each remembers.
inline constexpr size_t kRememberedIds = 1024;

namespace detail {

/// The MD5 of @p text, in lower-case hex (RFC 1321): the identity ROS gives a definition.
inline std::string md5Hex(std::string_view text)
{
    static constexpr std::array<uint32_t, 64> k{
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
        0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
        0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
        0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
        0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
        0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
        0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
    static constexpr std::array<uint32_t, 16> shifts{7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21};

    std::string message(text);
    const uint64_t bits = static_cast<uint64_t>(text.size()) * 8U;
    message.push_back(static_cast<char>(0x80));
    while (message.size() % 64U != 56U) {
        message.push_back('\0');
    }
    for (unsigned byte = 0; byte < 8U; ++byte) {
        message.push_back(static_cast<char>((bits >> (8U * byte)) & 0xffU));
    }

    std::array<uint32_t, 4> h{0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
    for (size_t block = 0; block < message.size(); block += 64U) {
        std::array<uint32_t, 16> w{};
        for (size_t word = 0; word < 16U; ++word) {
            for (size_t byte = 0; byte < 4U; ++byte) {
                w[word] |= static_cast<uint32_t>(static_cast<unsigned char>(message[block + word * 4U + byte])) << (8U * byte);
            }
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        for (uint32_t i = 0; i < 64U; ++i) {
            uint32_t f = 0;
            uint32_t g = 0;
            if (i < 16U) {
                f = (b & c) | (~b & d);
                g = i;
            } else if (i < 32U) {
                f = (d & b) | (~d & c);
                g = (5U * i + 1U) % 16U;
            } else if (i < 48U) {
                f = b ^ c ^ d;
                g = (3U * i + 5U) % 16U;
            } else {
                f = c ^ (b | ~d);
                g = (7U * i) % 16U;
            }
            const uint32_t sum = a + f + k[i] + w[g];
            const uint32_t shift = shifts[(i / 16U) * 4U + i % 4U];
            a = d;
            d = c;
            c = b;
            b = b + ((sum << shift) | (sum >> (32U - shift)));
        }
        h[0] += a;
        h[1] += b;
        h[2] += c;
        h[3] += d;
    }

    static constexpr std::string_view digits = "0123456789abcdef";
    std::string hex;
    for (const uint32_t word : h) {
        for (unsigned byte = 0; byte < 4U; ++byte) {
            const uint32_t value = (word >> (8U * byte)) & 0xffU;
            hex.push_back(digits[value >> 4U]);
            hex.push_back(digits[value & 0xfU]);
        }
    }
    return hex;
}

/// The type name, definition and MD5 of an envelope: @p fields (its own lines, before the nested one), then
/// `<Inner type> <member>`, as ROS generates them for a .msg of those lines.
template <typename Inner>
struct Envelope
{
    static std::string definition(std::string_view fields, std::string_view member)
    {
        const std::string inner = ros::message_traits::DataType<Inner>::value();
        return std::string(fields) + inner + " " + std::string(member) + "\n" + std::string(80, '=') + "\nMSG: " + inner
             + "\n" + ros::message_traits::Definition<Inner>::value();
    }

    static std::string md5(std::string_view fields, std::string_view member)
    {
        return md5Hex(std::string(fields) + ros::message_traits::MD5Sum<Inner>::value() + " " + std::string(member));
    }
};

inline constexpr std::string_view kCallFields = "uint64 id\n";
inline constexpr std::string_view kReplyFields = "uint64 id\nstring error\n";

/// The last kRememberedIds ids, the oldest out first.
class RecentIds
{
  public:
    /// False when @p id is remembered; else remembers it.
    bool insert(uint64_t id)
    {
        if (!this->ids_.insert(id).second) {
            return false;
        }
        this->order_.push_back(id);
        if (this->order_.size() > kRememberedIds) {
            this->ids_.erase(this->order_.front());
            this->order_.pop_front();
        }
        return true;
    }

    bool contains(uint64_t id) const { return this->ids_.contains(id); }

  private:
    std::unordered_set<uint64_t> ids_;
    std::deque<uint64_t>         order_;
};

/// A random first id, never zero.
inline uint64_t firstId()
{
    std::random_device random;
    const uint64_t     id = (static_cast<uint64_t>(random()) << 32U) ^ static_cast<uint64_t>(random());
    return id == 0 ? 1 : id;
}

}  // namespace detail

/// A call read by a server: answer it with reply() or refuse(), in this step or a later one.
template <typename Srv>
class Server;

template <typename Srv>
class Pending
{
  public:
    Pending(Server<Srv>& server, uint64_t id, typename Srv::Request request)
        : server_(&server), id_(id), request_(std::move(request))
    {
    }

    uint64_t                     id() const { return this->id_; }
    const typename Srv::Request& operator*() const { return this->request_; }
    const typename Srv::Request* operator->() const { return &this->request_; }

    void reply(const typename Srv::Response& response) { this->server_->reply(this->id_, response); }
    void refuse(std::string reason) { this->server_->refuse(this->id_, std::move(reason)); }

  private:
    Server<Srv>*          server_;
    uint64_t              id_;
    typename Srv::Request request_;
};

/// The server of Srv on a cycle: its input `<name>_request` and its output `<name>_reply`.
template <typename Srv>
class Server
{
  public:
    /// @p replyOptions are those of the output (a maxPayloadDynamic for a large response).
    template <hypha::OutputOption... Options>
    Server(hypha::detail::OwnerRef owner, const std::string& name, Options... replyOptions)
        : input(owner, name + "_request", hypha::advisory, hypha::perStep(kPerStep))
        , output(owner, name + "_reply", hypha::perStep(kPerStep), replyOptions...)
        , name_(name)
    {
    }

    /// @brief The calls of this step, at most kPerStep, each id once. Read it once per step.
    /// @throws std::logic_error when the input has no silence_ms.
    std::vector<Pending<Srv>> requests()
    {
        if (this->input.enabled() && this->input.untimed()) {
            throw std::logic_error("request_reply: the input " + this->name_ + "_request needs a silence_ms");
        }
        std::vector<Pending<Srv>> calls;
        for (const Call<Srv>& call : this->input.samples()) {
            if (!this->taken_.insert(call.id)) {
                ++this->repeats_;
                HYPHA_LOG_WARN("{}: call {} was taken before; it is dropped", this->name_, call.id);
                continue;
            }
            calls.emplace_back(*this, call.id, call.request);
        }
        return calls;
    }

    /// Sends the response to the call @p id (in a step).
    void reply(uint64_t id, const typename Srv::Response& response) { this->output.send({id, {}, response}); }

    /// Refuses the call @p id with @p reason (in a step).
    void refuse(uint64_t id, std::string reason)
    {
        this->output.send({id, reason.empty() ? std::string("refused") : std::move(reason), {}});
    }

    /// The calls dropped because their id was taken before.
    uint64_t repeats() const { return this->repeats_; }

    hypha::Arrivals<Call<Srv>> input;
    hypha::Output<Reply<Srv>>  output;

  private:
    std::string       name_;
    detail::RecentIds taken_;
    uint64_t          repeats_ = 0;
};

/// The client of Srv on a cycle: its output `<name>_request` and its input `<name>_reply`.
template <typename Srv>
class Client
{
  public:
    /// @p requestOptions are those of the output (a maxPayloadDynamic for a large request); never latched.
    template <hypha::OutputOption... Options>
    Client(hypha::detail::OwnerRef owner, const std::string& name, Options... requestOptions)
        : output(owner, name + "_request", requestOptions...)
        , input(owner, name + "_reply", hypha::advisory, hypha::unsupervised, hypha::perStep(kPerStep))
        , name_(name)
        , next_(detail::firstId())
    {
        static_assert((!std::is_same_v<Options, hypha::Latched> && ...), "request_reply: a request topic is never latched");
    }

    /// @brief Sends @p request in this step. @return Its id.
    uint64_t call(const typename Srv::Request& request)
    {
        const uint64_t id = this->next_++;
        this->output.send({id, request});
        return id;
    }

    /// @brief The first reply for @p id among the replies of this step. A reply for an id answered before (one of
    ///        the last kRememberedIds), or a second one in this step, is logged and counted. Read it once per step.
    std::optional<Reply<Srv>> reply(uint64_t id)
    {
        std::optional<Reply<Srv>> first;
        for (const Reply<Srv>& reply : this->input.samples()) {
            const bool again = this->answered_.contains(reply.id) || (first.has_value() && reply.id == id);
            if (again) {
                ++this->duplicates_;
                HYPHA_LOG_WARN("{}: another reply for call {}; the first one counts", this->name_, reply.id);
                continue;
            }
            if (reply.id == id) {
                first = reply;
            }
        }
        if (first) {
            this->answered_.insert(id);
        }
        return first;
    }

    /// The replies logged and left out: a second one for an id.
    uint64_t duplicates() const { return this->duplicates_; }

    hypha::Output<Call<Srv>>    output;
    hypha::Arrivals<Reply<Srv>> input;

  private:
    std::string       name_;
    uint64_t          next_;
    detail::RecentIds answered_;
    uint64_t          duplicates_ = 0;
};

/// A composed cycle for servers that run beside the cycle of the hypha::Node (its start throws hypha::ConfigError
/// for a table that is missing or refused, as runNode() exits for a Node, and std::runtime_error otherwise). A Node
/// that serves on its own cycle passes `*this` to Server and Client instead.
class ServiceCycle : public hypha::Cycle
{
  public:
    using hypha::Cycle::Cycle;

    template <typename Step>
    void start(Step step)
    {
        const std::expected<void, std::string> started = hypha::Cycle::start(std::move(step));
        if (started) {
            return;
        }
        if (this->startRefusedByConfiguration()) {
            throw hypha::ConfigError(started.error());
        }
        throw std::runtime_error(started.error());
    }
};

}  // namespace request_reply

// The ROS identity and the serialization of the envelopes.
namespace ros::message_traits {

template <typename Srv>
struct IsMessage<::request_reply::Call<Srv>> : std::true_type {};
template <typename Srv>
struct IsMessage<const ::request_reply::Call<Srv>> : std::true_type {};
template <typename Srv>
struct IsMessage<::request_reply::Reply<Srv>> : std::true_type {};
template <typename Srv>
struct IsMessage<const ::request_reply::Reply<Srv>> : std::true_type {};

template <typename Srv>
struct DataType<::request_reply::Call<Srv>>
{
    static const char* value()
    {
        static const std::string name = std::string(Srv::TYPE_NAME) + "Call";
        return name.c_str();
    }
    static const char* value(const ::request_reply::Call<Srv>&) { return value(); }
};

template <typename Srv>
struct DataType<::request_reply::Reply<Srv>>
{
    static const char* value()
    {
        static const std::string name = std::string(Srv::TYPE_NAME) + "Reply";
        return name.c_str();
    }
    static const char* value(const ::request_reply::Reply<Srv>&) { return value(); }
};

template <typename Srv>
struct MD5Sum<::request_reply::Call<Srv>>
{
    static const char* value()
    {
        static const std::string md5 =
            ::request_reply::detail::Envelope<typename Srv::Request>::md5(::request_reply::detail::kCallFields, "request");
        return md5.c_str();
    }
    static const char* value(const ::request_reply::Call<Srv>&) { return value(); }
};

template <typename Srv>
struct MD5Sum<::request_reply::Reply<Srv>>
{
    static const char* value()
    {
        static const std::string md5 =
            ::request_reply::detail::Envelope<typename Srv::Response>::md5(::request_reply::detail::kReplyFields, "response");
        return md5.c_str();
    }
    static const char* value(const ::request_reply::Reply<Srv>&) { return value(); }
};

template <typename Srv>
struct Definition<::request_reply::Call<Srv>>
{
    static const char* value()
    {
        static const std::string text = ::request_reply::detail::Envelope<typename Srv::Request>::definition(
            ::request_reply::detail::kCallFields, "request");
        return text.c_str();
    }
    static const char* value(const ::request_reply::Call<Srv>&) { return value(); }
};

template <typename Srv>
struct Definition<::request_reply::Reply<Srv>>
{
    static const char* value()
    {
        static const std::string text = ::request_reply::detail::Envelope<typename Srv::Response>::definition(
            ::request_reply::detail::kReplyFields, "response");
        return text.c_str();
    }
    static const char* value(const ::request_reply::Reply<Srv>&) { return value(); }
};

}  // namespace ros::message_traits

namespace ros::serialization {

template <typename Srv>
struct Serializer<::request_reply::Call<Srv>>
{
    template <typename Stream, typename T>
    inline static void allInOne(Stream& stream, T m)
    {
        stream.next(m.id);
        stream.next(m.request);
    }

    ROS_DECLARE_ALLINONE_SERIALIZER
};

template <typename Srv>
struct Serializer<::request_reply::Reply<Srv>>
{
    template <typename Stream, typename T>
    inline static void allInOne(Stream& stream, T m)
    {
        stream.next(m.id);
        stream.next(m.error);
        stream.next(m.response);
    }

    ROS_DECLARE_ALLINONE_SERIALIZER
};

}  // namespace ros::serialization
