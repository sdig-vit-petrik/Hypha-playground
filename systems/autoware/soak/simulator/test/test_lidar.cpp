// The ray cast against cases worked out by hand, and against the plain way to cast a ray: every ray at every box in three dimensions.

#include "soak_simulator/lidar.h"
#include "soak_simulator/route.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

using soak_simulator::Box;
using soak_simulator::GroundView;
using soak_simulator::Lidar;
using soak_simulator::LidarPoint;
using soak_simulator::Noise;
using soak_simulator::Stream;

constexpr double kDegree = std::numbers::pi / 180.0;
constexpr double kNear = 1e-5;

/// Two metres above the origin: rays at 45 degrees down, level and 45 degrees up, ahead, to the left, behind and to the right.
Lidar::Parameters small()
{
    Lidar::Parameters p{};
    p.z = 2.0;
    p.channels = 3;
    p.azimuth_steps = 4;
    p.elevation_min = -45.0 * kDegree;
    p.elevation_max = 45.0 * kDegree;
    p.range_min = 0.1;
    p.range_max = 50.0;
    return p;
}

struct Result
{
    std::vector<LidarPoint> points;
    std::vector<uint32_t>   hits;

    /// The point of a channel whose azimuth is @p azimuth_deg, or nothing.
    const LidarPoint* at(uint16_t channel, double azimuth_deg, double sensor_x = 0.0, double sensor_y = 0.0) const
    {
        for (const LidarPoint& point : points) {
            const double azimuth = std::atan2(point.y - sensor_y, point.x - sensor_x);
            if (point.channel == channel && std::abs(std::remainder(azimuth - azimuth_deg * kDegree, 2.0 * std::numbers::pi)) < 1e-3) {
                return &point;
            }
        }
        return nullptr;
    }
};

Result cast(const Lidar::Parameters& parameters, const std::vector<Box>& boxes, int64_t elapsed_ns = 0, const GroundView& ground = {})
{
    Lidar                  lidar(parameters);
    std::vector<std::byte> bytes(lidar.maxPoints() * sizeof(LidarPoint));
    Result                 result;
    result.hits.resize(boxes.size());
    result.points.resize(lidar.cast(ground, boxes, Noise(1, Stream::LIDAR, elapsed_ns), bytes, result.hits));
    std::memcpy(result.points.data(), bytes.data(), result.points.size() * sizeof(LidarPoint));
    return result;
}

void expectPoint(const LidarPoint* point, double x, double y, double z)
{
    ASSERT_NE(point, nullptr);
    EXPECT_NEAR(point->x, x, kNear);
    EXPECT_NEAR(point->y, y, kNear);
    EXPECT_NEAR(point->z, z, kNear);
}

}  // namespace

TEST(Lidar, FlatGroundIsARingForEachChannelThatLooksDown)
{
    const Result result = cast(small(), {});
    ASSERT_EQ(result.points.size(), 4U);  // the level rays and those that go up meet nothing
    expectPoint(result.at(0, 0.0), 2.0, 0.0, 0.0);
    expectPoint(result.at(0, 90.0), 0.0, 2.0, 0.0);
    expectPoint(result.at(0, 180.0), -2.0, 0.0, 0.0);
    expectPoint(result.at(0, 270.0), 0.0, -2.0, 0.0);
    EXPECT_EQ(result.points[0].intensity, Lidar::GROUND_INTENSITY);
    EXPECT_EQ(result.points[0].return_type, Lidar::RETURN_TYPE);
}

TEST(Lidar, TheSideOfABoxIsMetAtItsFace)
{
    // from x = 1 to 2, 3 m high: the ray that goes down meets the face at 1 m, 1 m below the lidar; the one that goes up, 1 m above it
    const Result result = cast(small(), {{1.5, 0.0, 0.0, 1.0, 1.0, 3.5, 77}});
    expectPoint(result.at(0, 0.0), 1.0, 0.0, 1.0);
    expectPoint(result.at(1, 0.0), 1.0, 0.0, 2.0);
    expectPoint(result.at(2, 0.0), 1.0, 0.0, 3.0);
    EXPECT_EQ(result.at(0, 0.0)->intensity, 77);
    EXPECT_EQ(result.hits[0], 3U);
    EXPECT_EQ(result.points.size(), 6U);  // and the ground on the other three sides
}

TEST(Lidar, ALowBoxIsMetFromAboveOrPassedOver)
{
    // half a metre high: at its face (x = 1) the ray is 1 m high, and it comes down to the height of the top at 1.5 m
    const Result top = cast(small(), {{1.5, 0.0, 0.0, 1.0, 1.0, 0.5, 77}});
    expectPoint(top.at(0, 0.0), 1.5, 0.0, 0.5);
    EXPECT_EQ(top.hits[0], 1U);
    // the box ends at 1.2 m: the ray goes over all of it to the ground
    const Result over = cast(small(), {{1.1, 0.0, 0.0, 0.2, 1.0, 0.5, 77}});
    expectPoint(over.at(0, 0.0), 2.0, 0.0, 0.0);
    EXPECT_EQ(over.hits[0], 0U);
}

TEST(Lidar, ABoxAboveTheGroundIsMetFromBelowOrPassedUnder)
{
    // from x = 1 to 2, its bottom 2.5 m high: at its face the ray that goes up is 3 m high and meets it; one box higher it comes to the bottom inside
    const Result face = cast(small(), {{1.5, 0.0, 0.0, 1.0, 1.0, 6.0, 77, 2.5}});
    expectPoint(face.at(2, 0.0), 1.0, 0.0, 3.0);
    expectPoint(face.at(0, 0.0), 2.0, 0.0, 0.0);  // the ground under it
    EXPECT_EQ(face.at(1, 0.0), nullptr);
    EXPECT_EQ(face.hits[0], 1U);
    expectPoint(cast(small(), {{1.5, 0.0, 0.0, 1.0, 1.0, 6.0, 77, 3.5}}).at(2, 0.0), 1.5, 0.0, 3.5);
    // the box ends before the ray is as high as its bottom
    EXPECT_EQ(cast(small(), {{1.5, 0.0, 0.0, 1.0, 1.0, 6.0, 77, 4.5}}).at(2, 0.0), nullptr);
}

TEST(Lidar, HillsAndPavementsAreMetWhereTheRayComesDownOnThem)
{
    auto p = small();
    p.channels = 32;
    p.azimuth_steps = 360;
    p.elevation_min = -30.0 * kDegree;
    p.elevation_max = 2.0 * kDegree;
    // a pavement on the left of a road along x
    const soak_simulator::Terrain terrain({2.0, 120.0, 0.15}, {-100.0, 100.0, -100.0, 100.0}, [](double, double y) { return y > 6.0; });
    const GroundView              ground(terrain, soak_simulator::Motion{10.0, 0.0, 0.0, 5.0, 0.0, 0.0});
    const Result                  result = cast(p, {}, 0, ground);
    size_t                        pavement = 0;
    ASSERT_GT(result.points.size(), 8000U);
    for (const LidarPoint& point : result.points) {
        // a step of the walk is straight: a kerb in it is a ramp as long as the step
        const bool kerb = point.y > 5.0F && point.y < 7.0F;
        ASSERT_NEAR(point.z, ground.height(point.x, point.y), kerb ? 0.15 : 0.02) << point.x << ", " << point.y;
        pavement += point.y > 7.0F ? 1 : 0;
    }
    EXPECT_GT(pavement, 1000U);
    // a wall hides the ground behind it, and what stands on the ground is on it
    const Result wall = cast(p, {{8.0, 0.0, 0.0, 0.5, 60.0, 5.0, 77}}, 0, ground);
    EXPECT_GT(wall.hits[0], 1000U);
    EXPECT_TRUE(std::ranges::none_of(wall.points, [](const LidarPoint& point) { return point.x > 8.3F && std::abs(point.y) < 3.0F * point.x; }));
}

TEST(Lidar, WhatStandsBehindIsHidden)
{
    const Box near{5.0, 0.0, 0.0, 2.0, 2.0, 3.0, 10};
    const Box far{10.0, 0.0, 0.0, 2.0, 2.0, 3.0, 20};
    for (const bool near_first : {true, false}) {
        const Result result = near_first ? cast(small(), {near, far}) : cast(small(), {far, near});
        expectPoint(result.at(1, 0.0), 4.0, 0.0, 2.0);
        EXPECT_EQ(result.hits[near_first ? 0 : 1], 1U);
        EXPECT_EQ(result.hits[near_first ? 1 : 0], 0U);
    }
    // and over a low box the high one behind it is seen
    const Result result = cast(small(), {{5.0, 0.0, 0.0, 2.0, 2.0, 1.0, 10}, far});
    expectPoint(result.at(1, 0.0), 9.0, 0.0, 2.0);
}

TEST(Lidar, ATurnedBoxIsMetAtItsCornerAndBehindTheVehicleToo)
{
    // a square of 2 m on its corner, ahead and behind, where the azimuth goes from 180 to -180 degrees
    const double corner = 5.0 - std::sqrt(2.0);
    expectPoint(cast(small(), {{5.0, 0.0, 45.0 * kDegree, 2.0, 2.0, 3.0, 1}}).at(1, 0.0), corner, 0.0, 2.0);
    expectPoint(cast(small(), {{-5.0, 0.0, 45.0 * kDegree, 2.0, 2.0, 3.0, 1}}).at(1, 180.0), -corner, 0.0, 2.0);
    // 10 m long, along y: the length is what the heading turns
    expectPoint(cast(small(), {{5.0, 4.0, 90.0 * kDegree, 10.0, 2.0, 3.0, 1}}).at(1, 0.0), 4.0, 0.0, 2.0);
}

TEST(Lidar, TheMountMovesTheRays)
{
    auto p = small();
    p.x = 1.0;
    p.y = 0.5;
    const Result result = cast(p, {{5.0, 0.0, 0.0, 2.0, 2.0, 3.0, 1}});
    expectPoint(result.at(0, 90.0, 1.0, 0.5), 1.0, 2.5, 0.0);
    expectPoint(result.at(1, 0.0, 1.0, 0.5), 4.0, 0.5, 2.0);
}

TEST(Lidar, NothingIsMetBeyondTheRangeOrBeforeIt)
{
    auto p = small();
    p.range_max = 3.9;
    EXPECT_EQ(cast(p, {{5.0, 0.0, 0.0, 2.0, 2.0, 3.0, 1}}).at(1, 0.0), nullptr);
    p.range_max = 4.1;
    EXPECT_NE(cast(p, {{5.0, 0.0, 0.0, 2.0, 2.0, 3.0, 1}}).at(1, 0.0), nullptr);
    p.range_min = 3.0;  // the ground is at 2.8 m along the ray
    EXPECT_EQ(cast(p, {}).points.size(), 0U);
}

TEST(Lidar, ACloudIsTheOneOfThePlainWay)
{
    auto p = small();
    p.x = 1.4;
    p.y = -0.3;
    p.channels = 24;
    p.azimuth_steps = 360;
    p.elevation_min = -30.0 * kDegree;
    p.elevation_max = 5.0 * kDegree;
    std::mt19937                           random(7);
    std::uniform_real_distribution<double> place(-40.0, 40.0), turn(-4.0, 4.0), size(0.5, 12.0), height(0.3, 4.0), above(0.0, 3.0);
    for (int round = 0; round < 20; ++round) {
        std::vector<Box> boxes;
        for (int i = 0; i < 12; ++i) {
            const double bottom = i % 3 == 0 ? above(random) : 0.0;  // some hang in the air, as the crown of a tree
            const Box    box{place(random), place(random), turn(random), size(random), size(random), bottom + height(random), 50, bottom};
            if (std::hypot(box.x, box.y) > 10.0) {  // the lidar is in none
                boxes.push_back(box);
            }
        }
        const Result result = cast(p, boxes);

        std::vector<uint32_t> hits(boxes.size());
        size_t                next = 0;
        for (size_t a = 0; a < p.azimuth_steps; ++a) {
            for (size_t c = 0; c < p.channels; ++c) {
                const double azimuth = 2.0 * std::numbers::pi * static_cast<double>(a) / static_cast<double>(p.azimuth_steps);
                const double elevation = p.elevation_min + (p.elevation_max - p.elevation_min) * static_cast<double>(c) / 23.0;
                const double ray[3] = {std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
                double       range = ray[2] < 0.0 ? -p.z / ray[2] : std::numeric_limits<double>::infinity();
                size_t       target = boxes.size();
                for (size_t b = 0; b < boxes.size(); ++b) {
                    const double cosine = std::cos(boxes[b].heading);
                    const double sine = std::sin(boxes[b].heading);
                    const double dx = p.x - boxes[b].x;
                    const double dy = p.y - boxes[b].y;
                    const double from[3] = {cosine * dx + sine * dy, cosine * dy - sine * dx, p.z - (boxes[b].bottom + boxes[b].top) / 2.0};
                    const double to[3] = {cosine * ray[0] + sine * ray[1], cosine * ray[1] - sine * ray[0], ray[2]};
                    const double half[3] = {boxes[b].length / 2.0, boxes[b].width / 2.0, (boxes[b].top - boxes[b].bottom) / 2.0};
                    double       in = 0.0;
                    double       out = std::numeric_limits<double>::infinity();
                    for (int axis = 0; axis < 3; ++axis) {
                        const double t1 = (-half[axis] - from[axis]) / to[axis];
                        const double t2 = (half[axis] - from[axis]) / to[axis];
                        in = std::max(in, std::min(t1, t2));
                        out = std::min(out, std::max(t1, t2));
                    }
                    if (in <= out && in < range) {
                        range = in;
                        target = b;
                    }
                }
                if (range < p.range_min || range > p.range_max) {
                    continue;
                }
                ASSERT_LT(next, result.points.size());
                const LidarPoint& point = result.points[next++];
                ASSERT_EQ(point.channel, c) << "azimuth " << a;
                ASSERT_NEAR(point.x, p.x + range * ray[0], 1e-4);
                ASSERT_NEAR(point.y, p.y + range * ray[1], 1e-4);
                ASSERT_NEAR(point.z, p.z + range * ray[2], 1e-4);
                if (target < boxes.size()) {
                    ++hits[target];
                }
            }
        }
        EXPECT_EQ(next, result.points.size());
        EXPECT_EQ(hits, result.hits);
    }
}

TEST(Lidar, TheNoiseIsAlongTheRayBoundedAndOfItsDeviation)
{
    auto p = small();
    p.channels = 20;
    p.azimuth_steps = 1000;
    p.elevation_min = -40.0 * kDegree;
    p.elevation_max = -10.0 * kDegree;
    p.range_stddev = 0.05;
    const Result result = cast(p, {}, 123'456'789);
    ASSERT_EQ(result.points.size(), 20'000U);
    double sum = 0.0;
    double squares = 0.0;
    for (const LidarPoint& point : result.points) {
        const double elevation = p.elevation_min + (p.elevation_max - p.elevation_min) * point.channel / 19.0;
        const double range = std::hypot(point.x, point.y, point.z - p.z);
        ASSERT_NEAR((point.z - p.z) / range, std::sin(elevation), 1e-5);
        const double error = range - p.z / -std::sin(elevation);
        ASSERT_LE(std::abs(error), Noise::BOUND * p.range_stddev + 1e-5);
        sum += error;
        squares += error * error;
    }
    EXPECT_NEAR(sum / 20'000.0, 0.0, 0.002);
    EXPECT_NEAR(std::sqrt(squares / 20'000.0), 0.05, 0.002);
    // of another cloud, other noise
    EXPECT_NE(result.points[0].x, cast(p, {}, 123'456'790).points[0].x);
}

TEST(Lidar, WhatMakesNoLidarIsRefused)
{
    for (const auto change : {+[](Lidar::Parameters& p) { p.channels = 1; }, +[](Lidar::Parameters& p) { p.azimuth_steps = 0; },
                              +[](Lidar::Parameters& p) { p.elevation_min = p.elevation_max; }, +[](Lidar::Parameters& p) { p.z = 0.0; },
                              +[](Lidar::Parameters& p) { p.range_max = p.range_min; }, +[](Lidar::Parameters& p) { p.range_stddev = -0.1; }}) {
        auto p = small();
        change(p);
        EXPECT_THROW(Lidar{p}, std::invalid_argument);
    }
    Lidar                  lidar(small());
    std::vector<std::byte> little(sizeof(LidarPoint));
    EXPECT_THROW(lidar.cast({}, {}, Noise(1, Stream::LIDAR, 0), little, {}), std::length_error);
}
