// A measuring tool, not a test: what one frame costs in the two copies of the typed API. It
// does what the node does for each frame, the copy of the SDK's buffer into the message
// (copyPixels of arena_device.cpp) and the publish, at the rate of the camera, and prints the
// time of each (test/performance.sh). Run with a subscriber, or the publish has nobody to send to.
//
//   arena_camera_publish_bench <bytes> <frame_rate> <seconds>

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <sensor_msgs/Image.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>


namespace {

using Clock = std::chrono::steady_clock;

double microseconds(Clock::duration duration)
{
    return std::chrono::duration<double, std::micro>(duration).count();
}

double percentile(std::vector<double> values, double fraction)
{
    std::ranges::sort(values);
    return values[static_cast<size_t>(fraction * static_cast<double>(values.size() - 1))];
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 4) {
        std::fprintf(stderr, "usage: arena_camera_publish_bench <bytes> <frame_rate> <seconds>\n");
        return 2;
    }
    const size_t bytes = std::strtoull(argv[1], nullptr, 10);
    const double rate = std::atof(argv[2]);
    const double seconds = std::atof(argv[3]);

    hypha::testing::Bus bus("arena_camera_bench");
    auto        publisher = bus.advertise<sensor_msgs::Image>(
        hypha::Topic{"/arena_camera_node/image_raw"}, hypha::maxPayloadDynamic(bytes + 4096)
    );

    const std::vector<uint8_t> sdk_buffer(bytes, 0x5A);  // what GetData() points to
    sensor_msgs::Image         image;
    image.height = 1;
    image.width = static_cast<uint32_t>(bytes);
    image.step = static_cast<uint32_t>(bytes);
    image.encoding = "mono8";

    std::vector<double> copy_us, publish_us;
    size_t              refused = 0;
    uint64_t            frame = 1;
    const auto          period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate));
    auto                next = Clock::now();
    const auto          end = next + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
    while (Clock::now() < end) {
        const auto start = Clock::now();
        image.data.resize(bytes);
        std::memcpy(image.data.data(), sdk_buffer.data(), bytes);
        image.header.stamp = hypha::toRosTime(hypha::now());
        ++frame;
        std::memcpy(image.data.data(), &frame, sizeof(frame));  // the counter of the camera double
        const auto copied = Clock::now();
        if (!publisher.publish(image)) {
            ++refused;
        }
        const auto published = Clock::now();
        copy_us.push_back(microseconds(copied - start));
        publish_us.push_back(microseconds(published - copied));
        next += period;
        std::this_thread::sleep_until(next);
    }
    std::printf(
        "bytes=%zu frames=%zu refused=%zu copy_us_median=%.0f copy_us_max=%.0f publish_us_median=%.0f "
        "publish_us_p99=%.0f publish_us_max=%.0f\n",
        bytes, copy_us.size(), refused, percentile(copy_us, 0.5), percentile(copy_us, 1.0), percentile(publish_us, 0.5),
        percentile(publish_us, 0.99), percentile(publish_us, 1.0)
    );
    return 0;
}
