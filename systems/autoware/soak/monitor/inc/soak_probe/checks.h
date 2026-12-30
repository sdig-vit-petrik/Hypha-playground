#pragma once

/// @file
/// What the probe computes between two of its lines, with no bus: the percentiles, the figures of one output, and the comparison of the pose and of
/// the tracks with the truth of the simulator. Every object has the size it was made with: nothing grows with time.

#include <autoware_perception_msgs/TrackedObjects.h>
#include <nav_msgs/Odometry.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace soak_probe {

/// Percentiles of values above 0, to 0.25 %: counts in bins that each are 0.5 % wide, from 1e-3 to 1e6. What is outside counts in the first or the last.
class Histogram
{
  public:
    void add(double value);
    void clear();
    uint64_t count() const { return count_; }
    double   max() const { return max_; }                 ///< exact
    double   percentile(double fraction) const;           ///< of (0, 1]; 0 with no value

  private:
    static constexpr double LOWEST = 1e-3;
    static constexpr double WIDTH = 1.005;                 // 1 ms at 200 ms: a drift of 10 ms must show
    static constexpr size_t BINS = 4156;                  // log(1e9) / log(1.005): up to 1e6

    std::array<uint32_t, BINS> bins_{};
    uint64_t                   count_{0};
    double                     max_{0.0};
};

/// One output of the stack in one window. The times are those of the sends, so a probe that is late does not see a silence that was not there.
class OutputWatch
{
  public:
    /// @param sent    the send, on the monotonic clock [ns]
    /// @param latency from header.stamp to the send, both on the wall clock [ns]
    void message(int64_t sent, int64_t latency);
    /// The longest time without a message up to @p now, the open one included, in s
    double gap(int64_t now) const;
    void   next();                                         ///< starts the next window; a gap goes on across it

    uint64_t         count() const { return count_; }
    uint64_t         future() const { return future_; }
    const Histogram& latency() const { return latency_; }  ///< in ms

    /// The time from which the first message is awaited
    void begin(int64_t now) { last_ = now; }

  private:
    int64_t   last_{0};
    int64_t   longest_{0};
    uint64_t  count_{0};
    uint64_t  future_{0};
    Histogram latency_;
};

int64_t nanosOf(const hypha_msgs::RosTime& stamp);
double  yawOf(const geometry_msgs::Quaternion& q);

/// The pose that the EKF says against the odometry of the simulator, at the stamp of the EKF: the truth is interpolated between the two around it.
/// A pose waits for a truth that is not older; one that finds none (too old, another frame, no simulator) counts as unchecked.
class PoseCheck
{
  public:
    void truth(const nav_msgs::Odometry& message);
    void estimate(const nav_msgs::Odometry& message);
    void next();

    uint64_t         compared() const { return horizontal_.count(); }
    uint64_t         unchecked() const { return unchecked_; }
    uint64_t         notFinite() const { return not_finite_; }
    const Histogram& horizontal() const { return horizontal_; }  ///< [m]
    const Histogram& heading() const { return heading_; }        ///< [degrees]
    double           height() const { return height_; }          ///< the largest, [m]

  private:
    struct Pose
    {
        int64_t stamp;
        double  x, y, z, yaw;
    };
    static constexpr size_t  TRUTHS = 256;               // 2.5 s at 100 Hz
    static constexpr size_t  WAITING = 64;
    static constexpr int64_t WIDEST = 200'000'000;       // [ns] between two truths that are interpolated

    static Pose poseOf(const nav_msgs::Odometry& message);
    void        compare(const Pose& estimate);

    std::string          frame_;                         // of the truth
    std::vector<Pose>    truths_;                        // a ring: next_truth_ is the oldest once it is full
    size_t               next_truth_{0};
    std::vector<Pose>    waiting_;
    Histogram            horizontal_, heading_;
    double               height_{0.0};
    uint64_t             unchecked_{0}, not_finite_{0};
};

/// The tracks against the objects of the simulator in the frame of the same stamp. A track and an object belong together when the centre of the track
/// is in the box of the object, widened by `margin`; the nearest pairs first. An object of class UNKNOWN is a thing that merely stands there: it
/// need not be tracked, and any number of tracks on it are no false tracks.
class TrackCheck
{
  public:
    /// The classes of the truth that are counted apart. The stack itself gives its tracks no class.
    enum Group : size_t { VEHICLE, BICYCLE, PEDESTRIAN, GROUPS };
    struct Count
    {
        uint64_t objects{0}, missed{0};
    };

    /// @param margin    [m] round the box of an object
    /// @param tolerance [ns] between the stamps of two frames that are the same
    TrackCheck(double margin, int64_t tolerance);

    void truth(const autoware_perception_msgs::TrackedObjects& message);
    void tracks(const autoware_perception_msgs::TrackedObjects& message);
    void next();

    uint64_t         frames() const { return frames_; }
    uint64_t         unchecked() const { return unchecked_; }
    uint64_t         notFinite() const { return not_finite_; }
    const Count&     of(Group group) const { return counts_[group]; }
    uint64_t         extra() const { return extra_; }
    /// How often an object had another track than the last one it had, up to a second before.
    uint64_t         switched() const { return switched_; }
    const Histogram& error() const { return error_; }     ///< [m], in the plane

  private:
    struct Object
    {
        double   x, y, cosine, sine, half_length, half_width;
        Group    group;                                   // GROUPS: need not be tracked
        uint64_t id;
    };
    struct Point
    {
        double   x, y;
        uint64_t id;
    };
    /// The track that an object had at a time.
    struct Follow
    {
        uint64_t object, track;
        int64_t  stamp;
    };
    template <typename Item>
    struct Frame
    {
        int64_t           stamp{std::numeric_limits<int64_t>::min()};
        std::string       frame_id;
        std::vector<Item> items;                          // cleared and filled again: it keeps its memory
    };
    struct Pair
    {
        double distance;
        size_t object, track;
    };
    static constexpr size_t FRAMES = 32;                  // 3 s at 10 Hz
    static constexpr size_t MAX_ITEMS = 1024;             // of one frame
    static constexpr int64_t FOLLOWED = 1'000'000'000;    // [ns] for which the track of an object is remembered

    bool   inside(const Object& object, const Point& track) const;
    void   compare(const Frame<Object>& truth, const Frame<Point>& tracks);
    void   follow(uint64_t object, uint64_t track, int64_t stamp);
    void   settle(int64_t newest);
    Frame<Object>* find(int64_t stamp);

    double                            margin_;
    int64_t                           tolerance_;
    std::array<Frame<Object>, FRAMES> truths_;
    size_t                            next_truth_{0};
    std::array<Frame<Point>, FRAMES>  waiting_;           // tracks whose truth has not come: a stamp of min() is an empty place
    size_t                            next_waiting_{0};
    std::vector<Pair>                 pairs_;             // of one comparison, kept for their memory
    std::vector<bool>                 object_matched_, track_matched_, track_explained_;
    std::vector<Follow>               follows_;           // of the last second
    std::array<Count, GROUPS>         counts_{};
    uint64_t                          frames_{0}, unchecked_{0}, not_finite_{0}, extra_{0}, switched_{0};
    Histogram                         error_;
};

}  // namespace soak_probe
