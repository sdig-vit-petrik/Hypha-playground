// The Hypha probe of the comparison. Its twin for ROS 1 is ros_probe.py: keep the two in step.
//
//   hypha_probe <input.csv> <output.csv> <rate_hz> <started_file>
//
// Replays the events of input.csv (generate_input.py) on the monotonic clock: for each row it
// publishes the Twist (linear.x its value, linear.y its index) or the Bool of the row's topic,
// and notes the monotonic time just before the publish call (t_sent_ns). It records the
// monotonic time on entering the callback of each message of the output topic, matched to its
// row by linear.x. The output file has one row per input row; the columns of an output that
// never came are empty. rate_hz is not used (the rates are in the input). started_file is
// created when the replay begins.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr const char*  OUTPUT_TOPIC = "/twist_mux/cmd_vel";
constexpr std::int64_t NANOS = 1'000'000'000;
constexpr std::int64_t READY_TIMEOUT = 60 * NANOS;
constexpr std::int64_t SETTLE = NANOS;
constexpr std::int64_t DRAIN = 3 * NANOS;
constexpr auto         TURN = hypha::Duration::fromMillis(10);
constexpr std::int64_t SPIN_NANOS = 300'000;

std::int64_t monotonicNanos()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()
    )
        .count();
}

struct Event
{
    std::int64_t stamp;
    bool         velocity;
    int          index;
    std::string  topic;
    std::int64_t value;
};

// One input row and what came back for it. Empty optionals print as empty columns.
struct Row
{
    std::optional<std::int64_t> sent;
    std::optional<std::int64_t> received;
    int                         outputs{};
    std::optional<int>          outInput;
};

std::vector<Event> readInput(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::vector<Event> events;
    std::string        line;
    std::getline(file, line);  // the header
    while (std::getline(file, line)) {
        std::istringstream fields(line);
        std::string        stamp, kind, input, index, topic, value;
        for (std::string* field : {&stamp, &kind, &input, &index, &topic, &value}) {
            std::getline(fields, *field, ',');
        }
        events.push_back(
            {std::stoll(stamp), kind == "velocity", std::stoi(index), topic, std::stoll(value)}
        );
    }
    return events;
}

template <typename T>
void column(std::ofstream& file, const std::optional<T>& value)
{
    file << ',';
    if (value) {
        file << *value;
    }
}

void writeRows(const std::string& path, const std::vector<Event>& events, const std::vector<Row>& rows)
{
    std::ofstream file(path);
    file << "stamp_ns,t_sent_ns,t_received_ns,outputs,out_input\n";
    for (std::size_t i = 0; i < events.size(); ++i) {
        file << events[i].stamp;
        column(file, rows[i].sent);
        column(file, rows[i].received);
        file << ',' << rows[i].outputs;
        column(file, rows[i].outInput);
        file << '\n';
    }
}

// Runs the node's callbacks, at least once, until the monotonic time `due`. A probe that is
// late for an event still receives what has come, and the last SPIN_NANOS are not slept.
void runUntil(hypha::testing::Bus& node, std::int64_t due)
{
    do {
        const std::int64_t wait = due - monotonicNanos();
        (void)node.runFor(hypha::Duration::fromNanos(std::max(wait - SPIN_NANOS, std::int64_t{1})));
    } while (due > monotonicNanos());
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 5) {
        std::fprintf(
            stderr, "usage: hypha_probe <input.csv> <output.csv> <rate_hz> <started_file>\n"
        );
        return 2;
    }
    try {
        const std::vector<Event> events = readInput(argv[1]);
        std::vector<Row>         rows(events.size());
        std::unordered_map<std::int64_t, std::size_t> rowOfValue;
        for (std::size_t i = 0; i < events.size(); ++i) {
            if (events[i].velocity) {
                rowOfValue[events[i].value] = i;
            }
        }

        hypha::testing::Bus node("compare_probe");
        std::map<std::string, hypha::testing::Publisher<geometry_msgs::Twist>> twistPublishers;
        std::map<std::string, hypha::testing::Publisher<std_msgs::Bool>>       boolPublishers;
        for (const Event& event : events) {
            if (event.velocity && !twistPublishers.contains(event.topic)) {
                twistPublishers.emplace(
                    event.topic, node.advertise<geometry_msgs::Twist>(hypha::Topic{event.topic})
                );
            } else if (!event.velocity && !boolPublishers.contains(event.topic)) {
                boolPublishers.emplace(
                    event.topic, node.advertise<std_msgs::Bool>(hypha::Topic{event.topic})
                );
            }
        }
        std::size_t received = 0;
        const auto  output = node.subscribe<geometry_msgs::Twist>(
            hypha::Topic{OUTPUT_TOPIC},
            [&](const hypha::testing::MessagePtr<geometry_msgs::Twist>& message) {
                const std::int64_t now = monotonicNanos();
                Row& row = rows[rowOfValue.at(static_cast<std::int64_t>(message->linear.x))];
                if (!row.received) {
                    row.received = now;
                    row.outInput = static_cast<int>(message->linear.y);
                }
                ++row.outputs;
                ++received;
            }
        );

        const auto subscribed = [&] {
            for (const auto& [topic, publisher] : twistPublishers) {
                if (publisher.subscriberCount().value_or(0) == 0) {
                    return false;
                }
            }
            for (const auto& [topic, publisher] : boolPublishers) {
                if (publisher.subscriberCount().value_or(0) == 0) {
                    return false;
                }
            }
            return true;
        };
        const std::int64_t readyBy = monotonicNanos() + READY_TIMEOUT;
        while (!subscribed()) {
            if (monotonicNanos() > readyBy) {
                throw std::runtime_error("the node did not subscribe in time");
            }
            (void)node.runFor(TURN);
        }
        runUntil(node, monotonicNanos() + SETTLE);

        std::ofstream(argv[4]).close();
        const std::int64_t start = monotonicNanos();
        for (std::size_t i = 0; i < events.size(); ++i) {
            const Event& event = events[i];
            runUntil(node, start + event.stamp - events.front().stamp);
            if (event.velocity) {
                geometry_msgs::Twist message;
                message.linear.x = static_cast<double>(event.value);
                message.linear.y = event.index;
                rows[i].sent = monotonicNanos();
                (void)twistPublishers.at(event.topic).publish(message);
            } else {
                std_msgs::Bool message;
                message.data = event.value == 1;
                rows[i].sent = monotonicNanos();
                (void)boolPublishers.at(event.topic).publish(message);
            }
        }
        runUntil(node, monotonicNanos() + DRAIN);
        writeRows(argv[2], events, rows);
        std::fprintf(
            stderr,
            "hypha_probe: %zu outputs received, %llu frames lost before the probe read them\n",
            received,
            static_cast<unsigned long long>(output.missingSequences())
        );
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "hypha_probe: %s\n", error.what());
        return 1;
    }
}
