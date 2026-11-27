// A bare rate hypha::CycleNode: no ports, an empty step. Each step records CLOCK_MONOTONIC at
// its entry, the framework time of the step (wall) and the missed periods; after JITTER_SECONDS
// of steps it writes JITTER_OUT (csv, see analyze.py) and stops the node.
// The rate is `rate_hz` of the parameter file's [cycle] table (the program argument).
#include <hypha/hypha.h>

#include <sys/resource.h>
#include <time.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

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

struct Row
{
    std::int64_t entry;
    std::int64_t wall;
    std::uint64_t missed;
};

class Bare final : public hypha::CycleNode
{
  public:
    Bare()
    {
        const char* seconds = std::getenv("JITTER_SECONDS");
        this->seconds_ = seconds != nullptr ? std::atof(seconds) : 30.0;
        const char* out = std::getenv("JITTER_OUT");
        this->out_ = out != nullptr ? out : "bare.csv";
        this->rows_.reserve(200000);
    }

    void step(const hypha::CycleTime& time) override
    {
        const std::int64_t entry = monoNs();
        if (this->rows_.empty()) {
            this->first_ = entry;
            this->cpu0_ = cpuSeconds();
        }
        this->rows_.push_back({entry, time.now.nanos(), time.missed});
        if (static_cast<double>(entry - this->first_) * 1e-9 < this->seconds_) {
            return;
        }
        const double cpu = cpuSeconds() - this->cpu0_;
        std::FILE* file = std::fopen(this->out_.c_str(), "w");
        if (file != nullptr) {
            std::fprintf(file, "# cpu_s=%.6f span_s=%.6f\nentry_mono_ns,sched_ns,wall_ns,missed\n", cpu,
                         static_cast<double>(entry - this->first_) * 1e-9);
            for (const Row& row : this->rows_) {
                std::fprintf(file, "%lld,,%lld,%llu\n", static_cast<long long>(row.entry),
                             static_cast<long long>(row.wall), static_cast<unsigned long long>(row.missed));
            }
            std::fclose(file);
        }
        hypha::requestStop();
    }

  private:
    std::vector<Row> rows_;
    std::string out_;
    double seconds_{30.0};
    std::int64_t first_{0};
    double cpu0_{0.0};
};

}  // namespace

int main(int argc, char** argv)
{
    return hypha::runNode<Bare>(argc, argv, "jitter_bare");
}
