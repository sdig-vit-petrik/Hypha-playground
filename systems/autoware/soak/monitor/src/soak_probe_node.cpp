#include "soak_probe/soak_probe_node.h"

#include <autoware_perception_msgs/DetectedObjects.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <hypha/companions/node_state.h>
#include <hypha_log/hypha_log.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/PointCloud2.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

#include <algorithm>
#include <cerrno>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

HYPHA_LOG_MODULE_INIT("soak_probe")

namespace soak_probe {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

/// The seconds of a text: a variable of the environment is a text in the config
double secondsOf(const std::string& text)
{
    char*        end = nullptr;
    const double seconds = std::strtod(text.c_str(), &end);
    if (text.empty() || *end != '\0' || !(seconds >= 0.1 && seconds <= 3600.0)) {
        throw hypha::ConfigError("soak_probe: period_s: not a number of 0.1 to 3600: '" + text + "'");
    }
    return seconds;
}

/// The types an output of the config may have. Each begins with its header, so the stamp is in the first bytes.
template <typename M>
hypha::RawType typeOf()
{
    static_assert(std::is_same_v<decltype(M::header), std_msgs::Header>);
    return {ros::message_traits::DataType<M>::value(), ros::message_traits::MD5Sum<M>::value()};
}

hypha::RawType typeNamed(const std::string& name)
{
    const std::array types{typeOf<nav_msgs::Odometry>(), typeOf<nav_msgs::OccupancyGrid>(), typeOf<sensor_msgs::PointCloud2>(),
                           typeOf<geometry_msgs::PoseWithCovarianceStamped>(), typeOf<geometry_msgs::TwistWithCovarianceStamped>(),
                           typeOf<autoware_perception_msgs::DetectedObjects>(), typeOf<autoware_perception_msgs::TrackedObjects>(),
                           typeOf<tier4_perception_msgs::DetectedObjectsWithFeature>()};
    std::string known;
    for (const hypha::RawType& type : types) {
        if (type.dataType == name) {
            return type;
        }
        known += " " + type.dataType;
    }
    throw hypha::ConfigError("soak_probe: no output of type " + name + "; the types are" + known);
}

/// header.stamp of a ROS 1 encoded message that begins with a header: seq, secs, nsecs, each of four bytes, little endian
std::optional<int64_t> stampOf(std::span<const uint8_t> bytes)
{
    if (bytes.size() < 12) {
        return std::nullopt;
    }
    const auto word = [&](size_t at) {
        return static_cast<uint32_t>(bytes[at]) | static_cast<uint32_t>(bytes[at + 1]) << 8U | static_cast<uint32_t>(bytes[at + 2]) << 16U |
               static_cast<uint32_t>(bytes[at + 3]) << 24U;
    };
    hypha_msgs::RosTime stamp;
    stamp.secs = word(4);
    stamp.nsecs = word(8);
    return nanosOf(stamp);
}

/// @p text as a JSON string. What is not printable ASCII becomes a '?': a text of a node must not break the line.
void appendText(std::string& line, std::string_view text)
{
    line += '"';
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            line += '\\';
        }
        line += c >= ' ' && c <= '~' ? c : '?';
    }
    line += '"';
}

template <typename... Values>
void append(std::string& line, std::format_string<Values...> format, Values&&... values)
{
    std::format_to(std::back_inserter(line), format, std::forward<Values>(values)...);
}

/// [p50, p95, max], or null for no value
void appendErrors(std::string& line, const Histogram& histogram)
{
    if (histogram.count() == 0) {
        line += "null";
    } else {
        append(line, "[{:.3f},{:.3f},{:.3f}]", histogram.percentile(0.5), histogram.percentile(0.95), histogram.max());
    }
}

}  // namespace

SoakProbe::SoakProbe()
    : path_(config().required<std::string>("output", constraints::nonempty())),
      period_(hypha::Duration::fromSeconds(secondsOf(config().required<std::string>("period_s")))),
      tracks_(config("tracks").required<double>("margin_m", constraints::range(0.0, 100.0)),
              static_cast<int64_t>(config("tracks").required<double>("stamp_tolerance_ms", constraints::range(0.0, 1000.0)) * 1e6))
{
    // the names of the nodes in one text, because soak.py gives them in one variable of the environment
    const std::string names = config().required<std::string>("nodes", constraints::nonempty());
    for (size_t at = 0; at <= names.size();) {
        const size_t end = std::min(names.find(',', at), names.size());
        auto         node = std::make_unique<Watched>();
        node->name = names.substr(at, end - at);
        if (node->name.empty() || std::ranges::any_of(nodes_, [&](const auto& other) { return other->name == node->name; })) {
            throw hypha::ConfigError("soak_probe: nodes: an empty name or one that is there twice in '" + names + "'");
        }
        node->why.reserve(MAX_WHY);
        nodes_.push_back(std::move(node));
        at = end + 1;
    }
    for (const hypha::ConfigView& entry : config().list("outputs")) {
        auto output = std::make_unique<Output>();
        output->topic = entry.required<std::string>("topic", constraints::nonempty());
        output->type = entry.required<std::string>("type");
        output->queue = entry.required<uint32_t>("queue", constraints::range(1, 256));
        static_cast<void>(typeNamed(output->type));
        if (std::ranges::any_of(outputs_, [&](const auto& other) { return other->topic == output->topic; })) {
            throw hypha::ConfigError("soak_probe: the output " + output->topic + " is there twice");
        }
        outputs_.push_back(std::move(output));
    }
    std::FILE* file = std::fopen(path_.c_str(), "a");
    if (file == nullptr) {
        throw hypha::ConfigError("soak_probe: cannot write " + path_ + ": " + std::strerror(errno));
    }
    std::fclose(file);
    line_.reserve(16384);
}

SoakProbe::~SoakProbe()
{
    if (window_began_ == 0) {  // never set up
        return;
    }
    try {
        this->writeLine();  // the rest since the last line: what was lost in the last minute is in it
    } catch (const std::exception& error) {
        HYPHA_LOG_ERROR("the last line is not written: {}", error.what());
    }
}

void SoakProbe::setup(hypha::Node& node)
{
    for (size_t i = 0; i < nodes_.size(); ++i) {
        nodes_[i]->subscriber = node.subscribe<hypha_msgs::NodeState>(hypha::Topic{"/" + nodes_[i]->name + "/state"}, hypha::bind<&SoakProbe::onState>(*this, i));
    }
    for (size_t i = 0; i < outputs_.size(); ++i) {
        Output& output = *outputs_[i];
        output.subscriber = hypha::require(
            hypha::subscribeRawOfType(output.topic, typeNamed(output.type), hypha::bind<&SoakProbe::onOutput>(*this, i), output.queue), output.topic);
    }
    truth_pose_subscriber_ = node.subscribe<nav_msgs::Odometry>("truth_odometry", hypha::bind<&SoakProbe::onTruthPose>(*this), hypha::queueSize(256));
    pose_subscriber_ = node.subscribe<nav_msgs::Odometry>("odometry", hypha::bind<&SoakProbe::onPose>(*this), hypha::queueSize(256));
    truth_objects_subscriber_ = node.subscribe<autoware_perception_msgs::TrackedObjects>("truth_objects", hypha::bind<&SoakProbe::onTruthObjects>(*this));
    tracks_subscriber_ = node.subscribe<autoware_perception_msgs::TrackedObjects>("tracks", hypha::bind<&SoakProbe::onTracks>(*this));
    timer_ = node.timer(period_, hypha::bind<&SoakProbe::onPeriod>(*this));

    window_began_ = hypha::steadyNow().nanos();
    for (const auto& output : outputs_) {
        output->watch.begin(window_began_);
    }
    hypha::setState(hypha::ready());
}

void SoakProbe::onOutput(size_t index, const hypha::RawSample& sample)
{
    const std::optional<int64_t> stamp = stampOf(sample.bytes);
    if (!stamp.has_value()) {
        HYPHA_LOG_ERROR_THROTTLE(60.0, "a message of {} bytes on {} has no header", sample.bytes.size(), outputs_[index]->topic);
        return;
    }
    // The send in wall time comes from its monotonic stamp. frameworkSent is no send time: a cycle writes the time of its step there, which leaves
    // out the work of the step. The wall clock is read last, so a latency is never below 0 for the time between the two readings.
    const int64_t sent = sample.transportSent.nanos();
    const int64_t steady = hypha::steadyNow().nanos();
    const int64_t wall = hypha::now().nanos();
    outputs_[index]->watch.message(sent, wall - (steady - sent) - *stamp);
}

void SoakProbe::onState(size_t index, const hypha_msgs::NodeState::ConstPtr& message)
{
    Watched&                     node = *nodes_[index];
    const hypha_msgs::NodeState& state = *message;
    Counters                     sum;
    sum.log_dropped = state.log_lines_dropped;
    sum.log_failed = state.log_write_failures;
    for (const hypha_msgs::RequiredInput& input : state.inputs) {
        sum.dropped += input.dropped;
        sum.rejected += input.rejected;
        sum.undecodable += input.undecodable;
    }
    const auto because = [&](std::string text) {
        text.resize(std::min(text.size(), MAX_WHY_BYTES));
        if (node.why.size() < MAX_WHY && std::ranges::find(node.why, text) == node.why.end()) {
            node.why.push_back(std::move(text));
        }
    };
    // Only a change of the counters names its inputs: a node that lost one message in the warm-up would else say so for a week.
    if (sum.dropped != node.counters.dropped || sum.rejected != node.counters.rejected || sum.undecodable != node.counters.undecodable) {
        for (const hypha_msgs::RequiredInput& input : state.inputs) {
            if (input.dropped + input.rejected + input.undecodable != 0) {
                because(std::format("{} since the start: dropped {}, rejected {}, undecodable {}", input.topic, input.dropped, input.rejected, input.undecodable));
            }
        }
    }
    node.counters = sum;
    ++node.reports;
    const uint8_t judged = hypha::companions::judged(state);
    if (judged == hypha_msgs::NodeState::READY) {
        return;
    }
    ++(judged == hypha_msgs::NodeState::WAITING ? node.waiting : node.degraded);
    if (state.state != hypha_msgs::NodeState::READY && !state.reason.empty()) {
        because(state.reason);
    }
    for (const hypha_msgs::RequiredInput& input : state.inputs) {
        if (input.verdict != hypha_msgs::RequiredInput::USABLE || input.stagnant) {
            because(std::format("{} {}", input.topic, input.verdict == hypha_msgs::RequiredInput::NEVER_ARRIVED ? "never arrived" : input.verdict == hypha_msgs::RequiredInput::STALE ? "is stale" : "is stagnant"));
        }
    }
    for (const hypha_msgs::NodeCheck& check : state.checks) {
        if (check.level != hypha_msgs::NodeCheck::OK && check.level != hypha_msgs::NodeCheck::WARN) {
            because(std::format("check {}: {}", check.name, check.level == hypha_msgs::NodeCheck::NOT_SET ? "never set" : check.message));
        }
    }
}

void SoakProbe::onPeriod()
{
    this->writeLine();
}

void SoakProbe::writeLine()
{
    const int64_t now = hypha::steadyNow().nanos();
    const double  length = static_cast<double>(now - window_began_) * 1e-9;
    line_.clear();
    append(line_, R"({{"m":{:.3f},"w":{:.3f},"dt":{:.3f},"late":{:.1f},"o":{{)", static_cast<double>(now) * 1e-9, static_cast<double>(hypha::now().nanos()) * 1e-9, length,
           std::max(0.0, length * 1e3 - static_cast<double>(period_.nanos()) * 1e-6));
    for (const auto& output : outputs_) {
        const OutputWatch& watch = output->watch;
        const Histogram&   latency = watch.latency();
        line_ += &output == &outputs_.front() ? "" : ",";
        appendText(line_, output->topic);
        append(line_, ":[{},{:.3f},{},", watch.count(), watch.gap(now), output->subscriber.missingSequences());
        if (latency.count() == 0) {
            line_ += "null,null,null,null";
        } else {
            append(line_, "{:.3f},{:.3f},{:.3f},{:.3f}", latency.percentile(0.5), latency.percentile(0.9), latency.percentile(0.99), latency.max());
        }
        append(line_, ",{}]", watch.future());
        output->watch.next();
    }
    line_ += R"(},"s":{)";
    bool trouble = false;
    for (const auto& node : nodes_) {
        const Counters& c = node->counters;
        line_ += &node == &nodes_.front() ? "" : ",";
        appendText(line_, node->name);
        append(line_, ":[{},{},{},{},{},{},{},{}]", node->reports, node->waiting, node->degraded, c.dropped, c.rejected, c.undecodable, c.log_dropped, c.log_failed);
        trouble = trouble || !node->why.empty();
    }
    line_ += '}';
    if (trouble) {
        line_ += R"(,"why":{)";
        bool first = true;
        for (const auto& node : nodes_) {
            if (node->why.empty()) {
                continue;
            }
            line_ += first ? "" : ",";
            first = false;
            appendText(line_, node->name);
            line_ += ":[";
            for (const std::string& text : node->why) {
                line_ += &text == &node->why.front() ? "" : ",";
                appendText(line_, text);
            }
            line_ += ']';
        }
        line_ += '}';
    }
    for (const auto& node : nodes_) {
        node->reports = node->waiting = node->degraded = 0;
        node->why.clear();
    }
    append(line_, R"(,"pose":{{"n":{},"un":{},"bad":{},"xy":)", pose_.compared(), pose_.unchecked(), pose_.notFinite());
    appendErrors(line_, pose_.horizontal());
    line_ += R"(,"yaw":)";
    appendErrors(line_, pose_.heading());
    append(line_, R"(,"z":{:.3f}}},"tracks":{{"f":{},"un":{},"bad":{},"extra":{},"switch":{})", pose_.height(), tracks_.frames(), tracks_.unchecked(),
           tracks_.notFinite(), tracks_.extra(), tracks_.switched());
    for (const auto& [name, group] : {std::pair{"vehicle", TrackCheck::VEHICLE}, {"bicycle", TrackCheck::BICYCLE}, {"pedestrian", TrackCheck::PEDESTRIAN}}) {
        append(line_, R"(,"{}":[{},{}])", name, tracks_.of(group).objects, tracks_.of(group).missed);
    }
    line_ += R"(,"e":)";
    appendErrors(line_, tracks_.error());
    line_ += "}}\n";
    pose_.next();
    tracks_.next();
    window_began_ = now;

    // Opened for each line, so that a file that was moved away or a disk that was full for a while costs those lines alone. A line that is not
    // written is a hole, which the report finds.
    std::FILE* file = std::fopen(path_.c_str(), "a");
    const bool written = file != nullptr && std::fwrite(line_.data(), 1, line_.size(), file) == line_.size();
    const bool closed = file != nullptr && std::fclose(file) == 0;
    if (!written || !closed) {
        HYPHA_LOG_ERROR("cannot write {}: {}", path_, std::strerror(errno));
    }
}

}  // namespace soak_probe
