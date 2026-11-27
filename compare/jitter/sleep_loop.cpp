// The reference: a loop that sleeps to an absolute deadline on a grid (start + k * period).
// Linux: clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME). Other systems: sleep_until on the
// steady clock. usage: sleep_loop <rate_hz> <seconds> <out.csv>. A late wake-up skips to the
// next grid point after now (no burst), as a timer that counts missed periods does.
#include <sys/resource.h>
#include <time.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>
#include <chrono>

namespace {

std::int64_t monoNs()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::int64_t>(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

double cpuSeconds()
{
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec)
           + 1e-6 * static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec);
}

void sleepUntil(std::int64_t deadline)
{
#ifdef __linux__
    timespec ts{static_cast<time_t>(deadline / 1000000000), static_cast<long>(deadline % 1000000000)};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) != 0) {
    }
#else
    // steady_clock is CLOCK_MONOTONIC_RAW-based on macOS, not the clock monoNs() reads: sleep the
    // remaining span from the same reading instead.
    const std::int64_t remaining = deadline - monoNs();
    if (remaining > 0) {
        std::this_thread::sleep_for(std::chrono::nanoseconds(remaining));
    }
#endif
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 4) {
        return 2;
    }
    const double rate = std::atof(argv[1]);
    const double seconds = std::atof(argv[2]);
    const std::int64_t period = static_cast<std::int64_t>(1e9 / rate);
    struct Row
    {
        std::int64_t entry, sched;
    };
    std::vector<Row> rows;
    rows.reserve(static_cast<std::size_t>(rate * (seconds + 5)));
    const std::int64_t start = monoNs();
    const double cpu0 = cpuSeconds();
    std::int64_t next = start + period;
    for (;;) {
        sleepUntil(next);
        const std::int64_t entry = monoNs();
        rows.push_back({entry, next});
        if (static_cast<double>(entry - start) * 1e-9 >= seconds) {
            break;
        }
        const std::int64_t periods = (entry - next) / period + 1;
        next += periods * period;
    }
    const double cpu = cpuSeconds() - cpu0;
    std::FILE* file = std::fopen(argv[3], "w");
    if (file == nullptr) {
        return 1;
    }
    std::fprintf(file, "# cpu_s=%.6f span_s=%.6f\nentry_mono_ns,sched_ns,wall_ns,missed\n", cpu,
                 static_cast<double>(rows.back().entry - start) * 1e-9);
    for (const Row& row : rows) {
        std::fprintf(file, "%lld,%lld,,0\n", static_cast<long long>(row.entry), static_cast<long long>(row.sched));
    }
    std::fclose(file);
    return 0;
}
