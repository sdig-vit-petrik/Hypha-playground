// The ROS 1 reference: a roscpp node with one ros::Timer. Each callback records CLOCK_MONOTONIC
// and CLOCK_REALTIME at its entry and the timer's current_expected (ros::Time, the realtime
// clock); the scheduled time on the monotonic clock is entry_mono - (entry_real - expected).
// usage: ros_timer <rate_hz> <seconds> <out.csv>
#include <ros/ros.h>
#include <sys/resource.h>
#include <time.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

std::int64_t clockNs(clockid_t clock)
{
    timespec ts{};
    clock_gettime(clock, &ts);
    return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

double cpuSeconds()
{
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec)
           + 1e-6 * static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec);
}

struct Row
{
    std::int64_t entry, sched;
};

std::vector<Row> rows;
double cpu0 = 0, seconds = 30;
std::int64_t first = 0;
const char* outPath = "ros.csv";
bool done = false;

void onTimer(const ros::TimerEvent& event)
{
    const std::int64_t mono = clockNs(CLOCK_MONOTONIC);
    const std::int64_t real = clockNs(CLOCK_REALTIME);
    if (done) {
        return;
    }
    if (rows.empty()) {
        first = mono;
        cpu0 = cpuSeconds();
    }
    const std::int64_t expected = static_cast<std::int64_t>(event.current_expected.sec) * 1000000000
                                  + event.current_expected.nsec;
    rows.push_back({mono, mono - (real - expected)});
    if (static_cast<double>(mono - first) * 1e-9 < seconds) {
        return;
    }
    done = true;
    const double cpu = cpuSeconds() - cpu0;
    std::FILE* file = std::fopen(outPath, "w");
    if (file != nullptr) {
        std::fprintf(file, "# cpu_s=%.6f span_s=%.6f\nentry_mono_ns,sched_ns,wall_ns,missed\n", cpu,
                     static_cast<double>(mono - first) * 1e-9);
        for (const Row& row : rows) {
            std::fprintf(file, "%lld,%lld,,0\n", static_cast<long long>(row.entry), static_cast<long long>(row.sched));
        }
        std::fclose(file);
    }
    ros::shutdown();
}

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "jitter_ros_timer");
    ros::NodeHandle node;
    const double rate = std::atof(argv[1]);
    seconds = std::atof(argv[2]);
    outPath = argv[3];
    rows.reserve(100000);
    ros::Timer timer = node.createTimer(ros::Duration(1.0 / rate), onTimer);
    ros::spin();
    return 0;
}
