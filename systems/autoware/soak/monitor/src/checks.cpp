#include "soak_probe/checks.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>

namespace soak_probe {

namespace {
constexpr int64_t EMPTY = std::numeric_limits<int64_t>::min();
}

void Histogram::add(double value)
{
    double bin = value > LOWEST ? std::log(value / LOWEST) / std::log(WIDTH) : 0.0;
    bin = std::min(bin, static_cast<double>(BINS - 1));
    ++bins_[static_cast<size_t>(bin)];
    ++count_;
    max_ = std::max(max_, value);
}

void Histogram::clear()
{
    bins_.fill(0);
    count_ = 0;
    max_ = 0.0;
}

double Histogram::percentile(double fraction) const
{
    if (count_ == 0) {
        return 0.0;
    }
    const auto wanted = static_cast<uint64_t>(std::ceil(fraction * static_cast<double>(count_)));
    uint64_t   seen = 0;
    for (size_t bin = 0; bin < BINS; ++bin) {
        seen += bins_[bin];
        if (seen >= wanted) {
            return std::min(max_, LOWEST * std::pow(WIDTH, static_cast<double>(bin) + 0.5));
        }
    }
    return max_;
}

void OutputWatch::message(int64_t sent, int64_t latency)
{
    ++count_;
    longest_ = std::max(longest_, sent - last_);
    last_ = std::max(last_, sent);
    if (latency < 0) {
        ++future_;
    } else {
        latency_.add(static_cast<double>(latency) * 1e-6);
    }
}

double OutputWatch::gap(int64_t now) const
{
    return static_cast<double>(std::max(longest_, now - last_)) * 1e-9;
}

void OutputWatch::next()
{
    longest_ = 0;
    count_ = future_ = 0;
    latency_.clear();
}

int64_t nanosOf(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000LL + static_cast<int64_t>(stamp.nsecs);
}

double yawOf(const geometry_msgs::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

PoseCheck::Pose PoseCheck::poseOf(const nav_msgs::Odometry& message)
{
    const auto& pose = message.pose.pose;
    return {nanosOf(message.header.stamp), pose.position.x, pose.position.y, pose.position.z, yawOf(pose.orientation)};
}

void PoseCheck::truth(const nav_msgs::Odometry& message)
{
    const Pose pose = poseOf(message);
    if (!truths_.empty()) {
        const Pose& newest = truths_[(next_truth_ + truths_.size() - 1) % truths_.size()];
        if (pose.stamp <= newest.stamp) {  // the wall clock went back: what is kept is of another time
            truths_.clear();
            next_truth_ = 0;
        }
    }
    frame_ = message.header.frame_id;
    if (truths_.size() < TRUTHS) {
        truths_.push_back(pose);
        next_truth_ = 0;
    } else {
        truths_[next_truth_] = pose;
        next_truth_ = (next_truth_ + 1) % TRUTHS;
    }
    size_t kept = 0;
    for (const Pose& estimate : waiting_) {
        if (estimate.stamp <= pose.stamp) {
            this->compare(estimate);
        } else {
            waiting_[kept++] = estimate;
        }
    }
    waiting_.resize(kept);
}

void PoseCheck::estimate(const nav_msgs::Odometry& message)
{
    const Pose pose = poseOf(message);
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) || !std::isfinite(pose.yaw)) {
        ++not_finite_;
        return;
    }
    if (!truths_.empty() && message.header.frame_id != frame_) {
        ++unchecked_;
        return;
    }
    if (!truths_.empty() && pose.stamp <= truths_[(next_truth_ + truths_.size() - 1) % truths_.size()].stamp) {
        this->compare(pose);
        return;
    }
    if (waiting_.size() == WAITING) {
        waiting_.erase(waiting_.begin());
        ++unchecked_;
    }
    waiting_.push_back(pose);
}

/// The newest truth is not older than @p estimate
void PoseCheck::compare(const Pose& estimate)
{
    const size_t count = truths_.size();
    const auto   nth = [&](size_t i) -> const Pose& { return truths_[(next_truth_ + i) % count]; };
    size_t       low = 0;
    size_t       high = count;  // the first truth that is not older than the estimate
    while (low < high) {
        const size_t middle = (low + high) / 2;
        if (nth(middle).stamp < estimate.stamp) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    const Pose& after = nth(low);
    const Pose& before = low == 0 ? after : nth(low - 1);
    if ((low == 0 && after.stamp != estimate.stamp) || after.stamp - before.stamp > WIDEST) {
        ++unchecked_;
        return;
    }
    const double part = after.stamp == before.stamp ? 0.0 : static_cast<double>(estimate.stamp - before.stamp) / static_cast<double>(after.stamp - before.stamp);
    const auto   between = [&](double a, double b) { return a + part * (b - a); };
    const double turn = std::remainder(after.yaw - before.yaw, 2.0 * std::numbers::pi);
    const double yaw = std::remainder(estimate.yaw - (before.yaw + part * turn), 2.0 * std::numbers::pi);
    horizontal_.add(std::hypot(estimate.x - between(before.x, after.x), estimate.y - between(before.y, after.y)));
    heading_.add(std::abs(yaw) * 180.0 / std::numbers::pi);
    height_ = std::max(height_, std::abs(estimate.z - between(before.z, after.z)));
}

void PoseCheck::next()
{
    horizontal_.clear();
    heading_.clear();
    height_ = 0.0;
    unchecked_ = not_finite_ = 0;
}

namespace {

/// Half of the UUID of a track or an object: random bits enough.
uint64_t idOf(const autoware_perception_msgs::TrackedObject& object)
{
    uint64_t id = 0;
    static_assert(sizeof(object.object_id.uuid) == 2 * sizeof(id));
    std::memcpy(&id, &object.object_id.uuid[0], sizeof(id));
    return id;
}

TrackCheck::Group groupOf(const autoware_perception_msgs::TrackedObject& object)
{
    using Classification = autoware_perception_msgs::ObjectClassification;
    switch (object.classification.empty() ? Classification::UNKNOWN : object.classification[0].label) {
        case Classification::UNKNOWN: return TrackCheck::GROUPS;
        case Classification::BICYCLE: return TrackCheck::BICYCLE;
        case Classification::PEDESTRIAN: return TrackCheck::PEDESTRIAN;
        default: return TrackCheck::VEHICLE;
    }
}

}  // namespace

TrackCheck::TrackCheck(double margin, int64_t tolerance) : margin_(margin), tolerance_(tolerance) {}

TrackCheck::Frame<TrackCheck::Object>* TrackCheck::find(int64_t stamp)
{
    for (Frame<Object>& frame : truths_) {
        if (frame.stamp != EMPTY && std::abs(frame.stamp - stamp) <= tolerance_) {
            return &frame;
        }
    }
    return nullptr;
}

void TrackCheck::truth(const autoware_perception_msgs::TrackedObjects& message)
{
    Frame<Object>& frame = truths_[next_truth_];
    next_truth_ = (next_truth_ + 1) % FRAMES;
    frame.stamp = nanosOf(message.header.stamp);
    frame.frame_id = message.header.frame_id;
    frame.items.clear();
    for (const auto& object : message.objects) {
        const auto&  pose = object.kinematics.pose_with_covariance.pose;
        const double yaw = yawOf(pose.orientation);
        if (frame.items.size() < MAX_ITEMS) {
            frame.items.push_back({pose.position.x, pose.position.y, std::cos(yaw), std::sin(yaw), object.shape.dimensions.x / 2.0,
                                   object.shape.dimensions.y / 2.0, groupOf(object), idOf(object)});
        }
    }
    this->settle(frame.stamp);
}

/// Compares the waiting tracks whose truth is there now, and gives up those that are older than the newest truth and found none
void TrackCheck::settle(int64_t newest)
{
    for (Frame<Point>& waiting : waiting_) {
        if (waiting.stamp == EMPTY) {
            continue;
        }
        if (const Frame<Object>* truth = this->find(waiting.stamp)) {
            this->compare(*truth, waiting);
        } else if (waiting.stamp > newest) {
            continue;
        } else {
            ++unchecked_;
        }
        waiting.stamp = EMPTY;
    }
}

void TrackCheck::tracks(const autoware_perception_msgs::TrackedObjects& message)
{
    Frame<Point>& waiting = waiting_[next_waiting_];
    next_waiting_ = (next_waiting_ + 1) % FRAMES;
    if (waiting.stamp != EMPTY) {  // no truth came for the time of a whole ring
        ++unchecked_;
    }
    waiting.stamp = nanosOf(message.header.stamp);
    waiting.frame_id = message.header.frame_id;
    waiting.items.clear();
    for (const auto& object : message.objects) {
        const auto& position = object.kinematics.pose_with_covariance.pose.position;
        if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
            ++not_finite_;
        } else if (waiting.items.size() < MAX_ITEMS) {
            waiting.items.push_back({position.x, position.y, idOf(object)});
        } else {
            ++extra_;
        }
    }
    if (const Frame<Object>* truth = this->find(waiting.stamp)) {
        this->compare(*truth, waiting);
        waiting.stamp = EMPTY;
    }
}

bool TrackCheck::inside(const Object& object, const Point& track) const
{
    const double x = track.x - object.x;
    const double y = track.y - object.y;
    return std::abs(object.cosine * x + object.sine * y) <= object.half_length + margin_ &&
           std::abs(object.cosine * y - object.sine * x) <= object.half_width + margin_;
}

void TrackCheck::compare(const Frame<Object>& truth, const Frame<Point>& tracks)
{
    if (truth.frame_id != tracks.frame_id) {
        ++unchecked_;
        return;
    }
    ++frames_;
    std::erase_if(follows_, [&](const Follow& follow) { return std::abs(truth.stamp - follow.stamp) > FOLLOWED; });
    pairs_.clear();
    object_matched_.assign(truth.items.size(), false);
    track_matched_.assign(tracks.items.size(), false);
    track_explained_.assign(tracks.items.size(), false);
    for (size_t o = 0; o < truth.items.size(); ++o) {
        const Object& object = truth.items[o];
        for (size_t t = 0; t < tracks.items.size(); ++t) {
            if (!this->inside(object, tracks.items[t])) {
                continue;
            }
            if (object.group != GROUPS) {
                pairs_.push_back({std::hypot(tracks.items[t].x - object.x, tracks.items[t].y - object.y), o, t});
            } else {
                track_explained_[t] = true;
            }
        }
    }
    std::sort(pairs_.begin(), pairs_.end(), [](const Pair& a, const Pair& b) { return a.distance < b.distance; });
    for (const Pair& pair : pairs_) {
        if (!object_matched_[pair.object] && !track_matched_[pair.track]) {
            object_matched_[pair.object] = true;
            track_matched_[pair.track] = true;
            error_.add(pair.distance);
            this->follow(truth.items[pair.object].id, tracks.items[pair.track].id, truth.stamp);
        }
    }
    for (size_t o = 0; o < truth.items.size(); ++o) {
        if (truth.items[o].group != GROUPS) {
            Count& count = counts_[truth.items[o].group];
            ++count.objects;
            count.missed += object_matched_[o] ? 0U : 1U;
        }
    }
    for (size_t t = 0; t < tracks.items.size(); ++t) {
        extra_ += track_matched_[t] || track_explained_[t] ? 0U : 1U;
    }
}

void TrackCheck::follow(uint64_t object, uint64_t track, int64_t stamp)
{
    const auto last = std::ranges::find(follows_, object, &Follow::object);
    if (last == follows_.end()) {
        follows_.push_back({object, track, stamp});
        return;
    }
    switched_ += last->track != track ? 1U : 0U;
    last->track = track;
    last->stamp = stamp;
}

void TrackCheck::next()
{
    counts_ = {};
    frames_ = unchecked_ = not_finite_ = extra_ = switched_ = 0;
    error_.clear();
}

}  // namespace soak_probe
