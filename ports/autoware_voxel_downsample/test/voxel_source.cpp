// The synthetic source of the measurement: publishes one cloud of `points` random points on the
// input topic at `hz`, for `seconds`, each stamped with its send time, and subscribes to the output
// topic. Each output is timed on arrival: the time from the send of its input (the stamp, which the
// filter copies) to the callback of the subscriber. The node is not instrumented.
//
//   voxel_source <input topic> <output topic> <seconds> <hz> <points>

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "voxel_fixtures.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace {

using PointCloud2 = voxel_fixtures::PointCloud2;

/// The subscriber callback: records the time from the stamp of an output to its arrival, in ms.
struct MeasureLatency
{
    std::vector<double>* latenciesMs;

    void operator()(const hypha::testing::MessagePtr<PointCloud2>& message) const
    {
        const std::optional<hypha::Time> sent = hypha::fromRosTime(message->header.stamp);
        if (!sent.has_value()) {
            return;
        }
        const int64_t nanos = (hypha::now() - *sent).nanos();
        this->latenciesMs->push_back(static_cast<double>(nanos) / 1e6);
    }
};

/// The value at @p fraction of the sorted @p values.
double quantile(std::vector<double> values, double fraction)
{
    std::sort(values.begin(), values.end());
    const auto index = static_cast<std::size_t>(fraction * static_cast<double>(values.size() - 1) + 0.5);
    return values[index];
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 6) {
        std::fprintf(stderr, "usage: voxel_source <input topic> <output topic> <seconds> <hz> <points>\n");
        return 2;
    }
    const std::string inputTopic = argv[1];
    const std::string outputTopic = argv[2];
    const double seconds = std::strtod(argv[3], nullptr);
    const double hz = std::strtod(argv[4], nullptr);
    const std::size_t points = std::strtoull(argv[5], nullptr, 10);

    std::mt19937                          random(1);
    std::uniform_real_distribution<float> position(-50.0F, 50.0F);
    std::uniform_real_distribution<float> intensity(0.0F, 255.0F);
    std::vector<std::array<float, 4>>     cloudPoints;
    cloudPoints.reserve(points);
    for (std::size_t index = 0; index < points; ++index) {
        cloudPoints.push_back({position(random), position(random), position(random), intensity(random)});
    }
    voxel_fixtures::PointCloud2 cloud = voxel_fixtures::makeCloud(cloudPoints);

    hypha::testing::Bus node("voxel_source");
    // The publisher names its largest cloud (the input of the filter is bounded by its publisher).
    const hypha::MaxPayloadDynamic bound =
        hypha::maxPayloadDynamic(static_cast<uint64_t>(cloud.data.size()) + 4096U);
    hypha::testing::Publisher<PointCloud2> publisher =
        node.advertise<PointCloud2>(hypha::Topic{inputTopic}, bound);
    std::vector<double>            latenciesMs;
    hypha::testing::Subscriber<PointCloud2> output =
        node.subscribe<PointCloud2>(hypha::Topic{outputTopic}, MeasureLatency{&latenciesMs});

    const hypha::Duration period = hypha::Duration::fromSeconds(1.0 / hz);
    const auto            start = std::chrono::steady_clock::now();
    const auto            end = start + std::chrono::duration<double>(seconds);
    uint64_t              sent = 0;
    uint64_t              refused = 0;
    while (std::chrono::steady_clock::now() < end) {
        cloud.header.stamp = hypha::toRosTime(hypha::now());
        if (publisher.publish(cloud)) {
            ++sent;
        } else {
            ++refused;
        }
        // Runs the node's callbacks, the subscriber among them, until the next send.
        if (!node.runFor(period).ok()) {
            std::fprintf(stderr, "voxel_source: the node stopped\n");
            return 70;
        }
    }
    // The last outputs of the run.
    static_cast<void>(node.runFor(hypha::Duration::fromMillis(500)));

    std::printf("sent %llu refused %llu received %zu points %zu hz %.3f\n",
        static_cast<unsigned long long>(sent), static_cast<unsigned long long>(refused),
        latenciesMs.size(), points, hz);
    if (!latenciesMs.empty()) {
        const double sum = std::accumulate(latenciesMs.begin(), latenciesMs.end(), 0.0);
        std::printf("input to output (ms): n=%zu median=%.2f p99=%.2f max=%.2f mean=%.2f\n",
            latenciesMs.size(), quantile(latenciesMs, 0.5), quantile(latenciesMs, 0.99),
            *std::max_element(latenciesMs.begin(), latenciesMs.end()),
            sum / static_cast<double>(latenciesMs.size()));
    }
    return 0;
}
