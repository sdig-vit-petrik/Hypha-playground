#pragma once

/// @file
/// SoakProbe: reads the bus of the soak run and writes one line of JSON a period (a minute): how often and how late each main output came, how far the pose and
/// the tracks are from the truth of the simulator, and what each node says of itself on ~/state. The format is in ../judge.py, which judges it.
///
/// It decodes the poses, the tracks, the truth and the node states; of the other outputs it reads the header stamp alone, in the publisher's memory.

#include "soak_probe/checks.h"

#include <hypha/hypha.h>

#include <hypha_msgs/NodeState.h>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace soak_probe {

class SoakProbe final : public hypha::ApplicationNode
{
  public:
    /// Reads the parameter file. @throws hypha::ConfigError for an output of an unknown type or listed twice, a
    /// period that is no number, and a file that cannot be written.
    SoakProbe();
    ~SoakProbe() override;

    void setup(hypha::Node& node) override;

  private:
    /// The counters of a ~/state, summed over the inputs of the node.
    struct Counters
    {
        uint64_t dropped{0}, rejected{0}, undecodable{0}, log_dropped{0}, log_failed{0};
        bool     operator==(const Counters&) const = default;
    };
    struct Watched
    {
        std::string                                    name;
        uint64_t                                       reports{0}, waiting{0}, degraded{0};  // of this window
        Counters                                       counters;                             // of the last report
        std::vector<std::string>                       why;                                  // of this window, at most MAX_WHY
        hypha::Subscriber<hypha_msgs::NodeState>       subscriber;
    };
    struct Output
    {
        std::string          topic, type;
        size_t               queue;
        OutputWatch          watch;
        hypha::RawSubscriber subscriber;
    };
    static constexpr size_t MAX_WHY = 3;
    static constexpr size_t MAX_WHY_BYTES = 160;

    void onState(size_t index, const hypha_msgs::NodeState::ConstPtr& message);
    void onOutput(size_t index, const hypha::RawSample& sample);
    void onTruthObjects(const autoware_perception_msgs::TrackedObjects::ConstPtr& message) { tracks_.truth(*message); }
    void onTracks(const autoware_perception_msgs::TrackedObjects::ConstPtr& message) { tracks_.tracks(*message); }
    void onTruthPose(const nav_msgs::Odometry::ConstPtr& message) { pose_.truth(*message); }
    void onPose(const nav_msgs::Odometry::ConstPtr& message) { pose_.estimate(*message); }
    void onPeriod();
    /// Writes the window that ends now, and starts the next
    void writeLine();

    std::string                          path_;
    hypha::Duration                      period_;
    std::vector<std::unique_ptr<Watched>> nodes_;
    std::vector<std::unique_ptr<Output>> outputs_;
    PoseCheck                            pose_;
    TrackCheck                           tracks_;
    std::string                          line_;  // kept for its memory
    int64_t                              window_began_{0};
    hypha::Subscriber<nav_msgs::Odometry>                       truth_pose_subscriber_, pose_subscriber_;
    hypha::Subscriber<autoware_perception_msgs::TrackedObjects> truth_objects_subscriber_, tracks_subscriber_;
    hypha::Timer                                                timer_;
};

}  // namespace soak_probe
