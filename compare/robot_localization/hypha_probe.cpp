// The Hypha probe of the comparison. Its twin for ROS 1 is ros_probe.py: keep the two in step;
// that file says what the two modes do and what <output.csv> and sent.csv hold. In real time this
// one also writes node_state.txt, what the filter node reports about itself (ROS 1 has no such thing).
//
//   hypha_probe <input.csv> <output.csv> <rate_hz> <started_file>
//
// Real time (the default): a timer sends each row of input.csv when due. Lockstep (SIM_TIME set;
// the node runs with HYPHA_USE_SIM_TIME=1): the probe is the clock driver (Cycle::setClockDriver)
// with a step of half the period of the IMU: each step sends the rows due and then /clock. The
// filter's cycle runs the deadlines of its grid on the clock the driver sets, and the driver waits
// for it, so the update at D sees the messages sent before D, which is what the ROS probe does.

#include <hypha/hypha.h>

#include <hypha_msgs/NodeState.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <tf2_msgs/TFMessage.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr const char*  ODOM_TOPIC = "/wheel/odom";
constexpr const char*  IMU_TOPIC = "/imu/data";
constexpr const char*  OUTPUT_TOPIC = "/odometry/filtered";
constexpr const char*  TF_TOPIC = "/tf";
constexpr const char*  FILTER_NODE = "ekf_localization_node";
constexpr const char*  STATE_TOPIC = "/ekf_localization_node/state";
// A multiple of the period of the filter (33333333 ns) and of the 5 ms of the clock driver.
constexpr std::int64_t START_NS = 1'699'999'983'000'000'000;
constexpr auto         READY_TIMEOUT = std::chrono::seconds(60);
constexpr auto         SETTLE = std::chrono::seconds(1);
constexpr auto         DRAIN = std::chrono::seconds(3);
constexpr auto         TURN = hypha::Duration::fromMillis(10);
constexpr auto         REPLAY_TIMER = hypha::Duration::fromMicros(500);
constexpr auto         CLOCK_TIMEOUT = hypha::Duration::fromSeconds(30.0);
constexpr std::int64_t LOCKSTEP_DRAIN_NS = 1'000'000'000;
constexpr std::int64_t NANOS = 1'000'000'000;
constexpr std::size_t  VARIANCES = 12;

std::int64_t monotonicNanos()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()
    )
        .count();
}

// One row of the input: an odometry or an IMU message; values holds its non-empty columns.
struct Event
{
    std::int64_t                        t;
    bool                                imu;
    std::unordered_map<std::string, double> values;
};

std::vector<std::string> split(const std::string& line)
{
    std::vector<std::string> fields;
    std::istringstream       stream(line);
    std::string              field;
    while (std::getline(stream, field, ',')) {
        fields.push_back(field);
    }
    return fields;
}

std::vector<Event> readInput(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::string line;
    std::getline(file, line);
    const std::vector<std::string> columns = split(line);
    std::vector<Event>             events;
    while (std::getline(file, line)) {
        const std::vector<std::string> fields = split(line);
        Event event{std::stoll(fields.at(0)), fields.at(1) == "imu", {}};
        for (std::size_t i = 2; i < fields.size(); ++i) {
            if (!fields[i].empty()) {
                event.values[columns.at(i)] = std::stod(fields[i]);
            }
        }
        events.push_back(std::move(event));
    }
    return events;
}

hypha_msgs::RosTime rosTime(std::int64_t stamp)
{
    return {static_cast<std::uint32_t>(stamp / NANOS), static_cast<std::uint32_t>(stamp % NANOS)};
}

std::int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<std::int64_t>(stamp.secs) * NANOS + stamp.nsecs;
}

nav_msgs::Odometry odometryMessage(const Event& e, std::int64_t stamp)
{
    nav_msgs::Odometry m;
    m.header.stamp = rosTime(stamp);
    m.header.frame_id = "odom";
    m.child_frame_id = "base_link";
    m.pose.pose.orientation.w = 1.0;
    m.twist.twist.linear.x = e.values.at("linear_x");
    m.twist.twist.linear.y = e.values.at("linear_y");
    m.twist.twist.linear.z = e.values.at("linear_z");
    m.twist.twist.angular.x = e.values.at("angular_x");
    m.twist.twist.angular.y = e.values.at("angular_y");
    m.twist.twist.angular.z = e.values.at("angular_z");
    for (std::size_t i = 0; i < 3; ++i) {
        m.twist.covariance[7 * i] = std::pow(e.values.at("sigma_linear"), 2);
        m.twist.covariance[7 * (i + 3)] = std::pow(e.values.at("sigma_angular"), 2);
    }
    return m;
}

std::array<double, 9> diagonal(double variance)
{
    std::array<double, 9> covariance{};
    for (const std::size_t i : {0U, 4U, 8U}) {
        covariance[i] = variance;
    }
    return covariance;
}

sensor_msgs::Imu imuMessage(const Event& e, std::int64_t stamp)
{
    sensor_msgs::Imu m;
    m.header.stamp = rosTime(stamp);
    m.header.frame_id = "base_link";
    m.orientation.x = e.values.at("orientation_x");
    m.orientation.y = e.values.at("orientation_y");
    m.orientation.z = e.values.at("orientation_z");
    m.orientation.w = e.values.at("orientation_w");
    m.angular_velocity.x = e.values.at("angular_x");
    m.angular_velocity.y = e.values.at("angular_y");
    m.angular_velocity.z = e.values.at("angular_z");
    m.linear_acceleration.x = e.values.at("acceleration_x");
    m.linear_acceleration.y = e.values.at("acceleration_y");
    m.linear_acceleration.z = e.values.at("acceleration_z");
    m.orientation_covariance = diagonal(std::pow(e.values.at("sigma_orientation"), 2));
    m.angular_velocity_covariance = diagonal(std::pow(e.values.at("sigma_angular"), 2));
    m.linear_acceleration_covariance = diagonal(std::pow(e.values.at("sigma_acceleration"), 2));
    return m;
}

// What the outputs of the filter add up to: a row for each stamp, made by whichever of the
// `/odometry/filtered` and `/tf` messages of that stamp arrives first.
class Recorder
{
  public:
    void setStart(std::int64_t start)
    {
        this->start_ = start;
    }

    void onOutput(const nav_msgs::Odometry& m, std::int64_t now)
    {
        Row& row = this->rows_[stampNanos(m.header.stamp)];
        const auto& p = m.pose.pose.position;
        const auto& o = m.pose.pose.orientation;
        const auto& v = m.twist.twist.linear;
        const auto& w = m.twist.twist.angular;
        row.received = now;
        row.state = {p.x, p.y, p.z, o.x, o.y, o.z, o.w, v.x, v.y, v.z, w.x, w.y, w.z};
        for (std::size_t i = 0; i < 6; ++i) {
            row.variances[i] = m.pose.covariance[7 * i];
            row.variances[6 + i] = m.twist.covariance[7 * i];
        }
    }

    void onTf(const tf2_msgs::TFMessage& m, std::int64_t now)
    {
        const geometry_msgs::TransformStamped& t = m.transforms.at(0);
        Row&                                   row = this->rows_[stampNanos(t.header.stamp)];
        row.tfReceived = now;
        row.tfFrames = t.header.frame_id + ">" + t.child_frame_id;
    }

    void write(const std::string& path) const
    {
        std::ofstream file(path);
        file << "stamp_ns,t_ns,t_received_ns,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,var_x,var_y,var_z,"
                "var_roll,var_pitch,var_yaw,var_vx,var_vy,var_vz,var_wx,var_wy,var_wz,"
                "tf_t_received_ns,tf_frames\n";
        for (const auto& [stamp, row] : this->rows_) {
            if (!row.received) {
                continue;
            }
            file << stamp << ',' << stamp - this->start_ << ',' << *row.received;
            for (const double value : row.state) {
                file << ',' << std::format("{}", value);
            }
            for (const double value : row.variances) {
                file << ',' << std::format("{}", value);
            }
            file << ',' << (row.tfReceived ? std::format("{}", *row.tfReceived) : "") << ','
                 << row.tfFrames << '\n';
        }
    }

  private:
    struct Row
    {
        std::optional<std::int64_t>   received;
        std::array<double, 13>        state{};
        std::array<double, VARIANCES> variances{};
        std::optional<std::int64_t>   tfReceived;
        std::string                   tfFrames;
    };

    std::int64_t                 start_{0};
    std::map<std::int64_t, Row>  rows_;
};

void writeSent(const std::vector<Event>& events, const std::vector<std::int64_t>& sent)
{
    std::ofstream file("sent.csv");
    file << "t_ns,kind,t_sent_ns\n";
    for (std::size_t i = 0; i < events.size(); ++i) {
        file << events[i].t << ',' << (events[i].imu ? "imu" : "odom") << ',' << sent[i] << '\n';
    }
}

// What the node says about itself, as the last `~/state` it sent shows: its counts of samples it
// dropped and rejected per input, and of the steps of its cycle.
void writeNodeState(const hypha_msgs::NodeState& state)
{
    std::ofstream file("node_state.txt");
    for (const hypha_msgs::RequiredInput& input : state.inputs) {
        file << input.topic << " dropped=" << input.dropped << " rejected=" << input.rejected
             << " undecodable=" << input.undecodable << '\n';
    }
    for (const hypha_msgs::CycleState& cycle : state.cycles) {
        file << "cycle steps=" << cycle.steps
             << " missed_periods=" << cycle.missed_periods << " overruns=" << cycle.overruns
             << " max_step_ns=" << cycle.max_step_nanos << '\n';
    }
}

// Runs the node's callbacks until done() or the timeout. True when done() came first.
template <typename Done>
bool runUntil(hypha::Node& node, Done done, std::chrono::steady_clock::duration timeout)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        (void)node.runFor(TURN);
    }
    return true;
}

int runRealTime(
    const std::vector<Event>& events, const std::string& outputPath, const std::string& startedPath
)
{
    std::vector<std::int64_t> sent(events.size());
    Recorder                  recorder;
    hypha::Node               node("compare_probe");
    auto odomPub = node.advertise<nav_msgs::Odometry>(hypha::Topic{ODOM_TOPIC});
    auto imuPub = node.advertise<sensor_msgs::Imu>(hypha::Topic{IMU_TOPIC});
    auto outputSub = node.subscribe<nav_msgs::Odometry>(
        hypha::Topic{OUTPUT_TOPIC},
        [&](const hypha::MessagePtr<nav_msgs::Odometry>& message) {
            recorder.onOutput(*message, monotonicNanos());
        }
    );
    auto tfSub = node.subscribe<tf2_msgs::TFMessage>(
        hypha::Topic{TF_TOPIC},
        [&](const hypha::MessagePtr<tf2_msgs::TFMessage>& message) {
            recorder.onTf(*message, monotonicNanos());
        }
    );
    std::optional<hypha_msgs::NodeState> filterState;
    auto stateSub = node.subscribe<hypha_msgs::NodeState>(
        hypha::Topic{STATE_TOPIC},
        [&](const hypha::MessagePtr<hypha_msgs::NodeState>& message) {
            filterState = *message;
        }
    );

    const auto subscribed = [&] {
        return odomPub.subscriberCount().value_or(0) > 0
            && imuPub.subscriberCount().value_or(0) > 0;
    };
    if (!runUntil(node, subscribed, READY_TIMEOUT)) {
        throw std::runtime_error("the node did not subscribe in time");
    }
    runUntil(
        node,
        [] {
            return false;
        },
        SETTLE
    );

    const std::int64_t baseStamp = hypha::now().nanos();
    const std::int64_t start = monotonicNanos();
    recorder.setStart(baseStamp);
    std::size_t        next = 0;
    const hypha::Timer timer = node.timer(REPLAY_TIMER, [&] {
        while (next < events.size() && start + events[next].t <= monotonicNanos()) {
            const Event& event = events[next];
            if (event.imu) {
                const sensor_msgs::Imu message = imuMessage(event, baseStamp + event.t);
                sent[next] = monotonicNanos();
                (void)imuPub.publish(message);
            } else {
                const nav_msgs::Odometry message = odometryMessage(event, baseStamp + event.t);
                sent[next] = monotonicNanos();
                (void)odomPub.publish(message);
            }
            ++next;
        }
    });
    std::ofstream(startedPath).close();
    const auto sendingLimit =
        std::chrono::nanoseconds(events.back().t) + READY_TIMEOUT;
    runUntil(
        node,
        [&] {
            return next == events.size();
        },
        sendingLimit
    );
    runUntil(
        node,
        [] {
            return false;
        },
        DRAIN
    );
    recorder.write(outputPath);
    writeSent(events, sent);
    if (filterState) {
        writeNodeState(*filterState);
    }
    return 0;
}

// The clock driver: each step reads what the filter sent for the step before and sends the rows
// due at its time.
class Driver final : public hypha::CycleNode
{
  public:
    Output<nav_msgs::Odometry>    odom{*this, "odom"};
    Output<sensor_msgs::Imu>      imu{*this, "imu"};
    Arrivals<nav_msgs::Odometry>  filtered{*this, hypha::Topic{OUTPUT_TOPIC}, unsupervised, perStep(4)};
    Arrivals<tf2_msgs::TFMessage> tf{*this, hypha::Topic{TF_TOPIC}, unsupervised, perStep(4)};

    Driver(
        const std::vector<Event>& events,
        double                    stepHz,
        std::string               outputPath,
        std::string               startedPath
    )
        : events_(events)
        , stepHz_(stepHz)
        , outputPath_(std::move(outputPath))
        , startedPath_(std::move(startedPath))
        , sent_(events.size())
    {
        this->recorder_.setStart(START_NS);
    }

    void setup(hypha::Node&) override
    {
        this->setRate(hypha::Hz(this->stepHz_));
        hypha::ClockDriverOptions driver;
        driver.start = hypha::Time::fromNanos(START_NS);
        driver.timeout = CLOCK_TIMEOUT;
        driver.participants = {FILTER_NODE};
        this->setClockDriver(driver);
    }

    void step(const hypha::CycleTime& time) override
    {
        if (!this->started_) {
            std::ofstream(this->startedPath_).close();
            this->started_ = true;
        }
        const std::int64_t now = monotonicNanos();
        for (const nav_msgs::Odometry& message : this->filtered.samples()) {
            this->recorder_.onOutput(message, now);
        }
        for (const tf2_msgs::TFMessage& message : this->tf.samples()) {
            this->recorder_.onTf(message, now);
        }
        const std::int64_t elapsed = time.now.nanos() - START_NS;
        // The first step is at the start value, before the filter has acknowledged anything, and
        // what it sends is lost when the filter has not subscribed yet: the rows due at it go out
        // in the next step (their stamps are the same).
        const bool filterJoined = elapsed > 0;
        while (filterJoined && this->next_ < this->events_.size()
               && this->events_[this->next_].t <= elapsed) {
            const Event&       event = this->events_[this->next_];
            const std::int64_t stamp = START_NS + event.t;
            this->sent_[this->next_] = monotonicNanos();
            if (event.imu) {
                this->imu.send(imuMessage(event, stamp));
            } else {
                this->odom.send(odometryMessage(event, stamp));
            }
            ++this->next_;
        }
        const bool done = this->next_ == this->events_.size()
                       && elapsed > this->events_.back().t + LOCKSTEP_DRAIN_NS;
        if (done) {
            this->recorder_.write(this->outputPath_);
            writeSent(this->events_, this->sent_);
            hypha::requestStop();
        }
    }

  private:
    const std::vector<Event>&  events_;
    double                     stepHz_;
    std::string                outputPath_;
    std::string                startedPath_;
    std::vector<std::int64_t>  sent_;
    std::size_t                next_{0};
    bool                       started_{false};
    Recorder                   recorder_;
};

int runLockstep(
    const std::vector<Event>& events,
    double                    rateHz,
    const std::string&        outputPath,
    const std::string&        startedPath
)
{
    constexpr const char* PORTS_FILE = "probe.toml";
    std::ofstream(PORTS_FILE) << std::format(
        "[ports.outputs.odom]\ntopic = \"{}\"\n\n[ports.outputs.imu]\ntopic = \"{}\"\n",
        ODOM_TOPIC,
        IMU_TOPIC
    );
    std::string argv0 = "hypha_probe";
    std::string file = PORTS_FILE;
    char*       args[] = {argv0.data(), file.data()};
    return hypha::runNode<Driver>(
        2, args, "compare_probe", events, 2.0 * rateHz, outputPath, startedPath
    );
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
        if (std::getenv("SIM_TIME") != nullptr) {
            return runLockstep(events, std::stod(argv[3]), argv[2], argv[4]);
        }
        return runRealTime(events, argv[2], argv[4]);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "hypha_probe: %s\n", error.what());
        return 1;
    }
}
