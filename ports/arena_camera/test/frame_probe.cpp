// A measuring tool, not a test: subscribes to the image topic of the node for a while and
// prints one line of what arrived (test/performance.sh). The frames carry the counter of the
// camera double in their pixels, so the frames the camera made and the receiver did not get
// are counted from them.
//
//   arena_camera_probe <topic> <seconds>

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <sensor_msgs/Image.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "fake_arena.h"

namespace {

struct Frames
{
    void onImage(const hypha::testing::MessagePtr<sensor_msgs::Image>& image)
    {
        const hypha::Time arrived = hypha::now();
        const uint64_t    frame = fake_arena::frameOf(image->data.data());
        if (this->received == 0) {
            this->first_frame = frame;
            this->started = arrived;
        }
        ++this->received;
        this->last_frame = frame;
        this->bytes = image->data.size();
        const std::optional<hypha::Time> stamp = hypha::fromRosTime(image->header.stamp);
        if (stamp) {
            this->latencies_ms.push_back(static_cast<double>((arrived - *stamp).nanos()) * 1e-6);
        }
    }

    uint64_t            received = 0;
    uint64_t            first_frame = 0, last_frame = 0;
    size_t              bytes = 0;
    hypha::Time         started;
    std::vector<double> latencies_ms;
};

double percentile(std::vector<double> values, double fraction)
{
    if (values.empty()) {
        return 0.0;
    }
    std::ranges::sort(values);
    return values[static_cast<size_t>(fraction * static_cast<double>(values.size() - 1))];
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        std::fprintf(stderr, "usage: arena_camera_probe <topic> <seconds>\n");
        return 2;
    }
    const double seconds = std::atof(argv[2]);

    hypha::testing::Bus bus("arena_camera_probe");
    Frames      frames;
    hypha::testing::Subscriber<sensor_msgs::Image> image =
        bus.subscribe<sensor_msgs::Image>(hypha::Topic{argv[1]}, hypha::bind<&Frames::onImage>(frames));

    // The window starts with the first frame.
    while (frames.received == 0) {
        static_cast<void>(bus.runFor(hypha::Duration::fromMillis(50)));
    }
    static_cast<void>(bus.runFor(hypha::Duration::fromSeconds(seconds)));

    const double window = static_cast<double>((hypha::now() - frames.started).nanos()) * 1e-9;
    const uint64_t made = frames.last_frame - frames.first_frame + 1;
    std::printf(
        "received=%llu window_s=%.2f rate_hz=%.2f made=%llu lost=%llu missing_sequences=%llu bytes=%zu "
        "latency_ms_median=%.2f latency_ms_p99=%.2f latency_ms_max=%.2f\n",
        static_cast<unsigned long long>(frames.received), window, static_cast<double>(frames.received) / window,
        static_cast<unsigned long long>(made), static_cast<unsigned long long>(made - frames.received),
        static_cast<unsigned long long>(image.missingSequences()), frames.bytes, percentile(frames.latencies_ms, 0.5),
        percentile(frames.latencies_ms, 0.99), percentile(frames.latencies_ms, 1.0)
    );
    return 0;
}
