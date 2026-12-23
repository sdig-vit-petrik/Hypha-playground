// The road: that a lap ends where the next begins, to the bit and for ever, and that the speed, the yaw rate and the acceleration are the
// derivatives of the position and the heading.

#include "soak_simulator/route.h"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {

using soak_simulator::Lane;
using soak_simulator::Motion;
using soak_simulator::Route;

constexpr int64_t kSecond = 1'000'000'000;
constexpr int64_t kLap = 90 * kSecond + 7;  // no divisor of a day
/// Each lane is where it was after each four laps.
constexpr int64_t kPeriod = 4 * kLap;
constexpr int64_t kPeriodsOf30Days = 30 * 86'400 * kSecond / kPeriod;

const Lane kLanes[] = {{0.0, 1, 0.0}, {-3.8, 1, 0.03}, {4.0, -1, 0.45}, {4.0, 2, 0.9}, {-7.5, 0, 0.65}, {-7.0, -1, 0.3, 4, true}};

Route::Parameters parameters()
{
    Route::Parameters p;
    p.lap_ns = kLap;
    p.center_x = 10.0;
    p.center_y = -20.0;
    p.x_cos = {80.0, 8.0, 0.0, 8.0};
    p.y_sin = {75.0, -7.5, 0.0, 7.5};
    p.speed_variation = 0.3;
    p.speed_waves = 2;
    return p;
}

void expectSame(const Motion& a, const Motion& b)
{
    // to the bit, not nearly
    EXPECT_EQ(a.x, b.x);
    EXPECT_EQ(a.y, b.y);
    EXPECT_EQ(a.heading, b.heading);
    EXPECT_EQ(a.speed, b.speed);
    EXPECT_EQ(a.yaw_rate, b.yaw_rate);
    EXPECT_EQ(a.acceleration, b.acceleration);
}

}  // namespace

TEST(Route, EveryPeriodIsTheFirstToTheBit)
{
    const Route route(parameters());
    for (const Lane& lane : kLanes) {
        for (int64_t t = 0; t < kPeriod; t += 1'777'777'777) {
            const Motion first = route.at(t, lane);
            expectSame(first, route.at(t + lane.every * kLap, lane));
            expectSame(first, route.at(t + kPeriodsOf30Days * kPeriod, lane));
            expectSame(first, route.at(t - kPeriod, lane));  // the clock was set back beyond the start
        }
    }
}

TEST(Route, ALapEndsWhereTheNextBegins)
{
    const Route route(parameters());
    for (const Lane& lane : kLanes) {
        const Motion before = route.at(lane.every * kLap - 1, lane);
        const Motion after = route.at(lane.every * kLap, lane);
        // one nanosecond apart
        EXPECT_NEAR(before.x, after.x, 1e-7);
        EXPECT_NEAR(before.y, after.y, 1e-7);
        EXPECT_NEAR(std::remainder(before.heading - after.heading, 2.0 * std::numbers::pi), 0.0, 1e-8);
        EXPECT_NEAR(before.speed, after.speed, 1e-7);
        EXPECT_NEAR(before.yaw_rate, after.yaw_rate, 1e-8);
        EXPECT_NEAR(before.acceleration, after.acceleration, 1e-7);
    }
}

TEST(Route, TheRatesAreTheDerivativesEverywhere)
{
    const Route       route(parameters());
    constexpr int64_t kHalf = 500'000;  // of the difference: 1 ms
    constexpr double  kWidth = 2.0 * kHalf * 1e-9;
    for (const Lane& lane : kLanes) {
        for (int64_t t = 0; t < 2 * kLap; t += 1'234'567'891) {
            const Motion a = route.at(t - kHalf, lane);
            const Motion b = route.at(t + kHalf, lane);
            const Motion now = route.at(t, lane);
            EXPECT_GE(now.speed, 0.0);
            EXPECT_NEAR((b.x - a.x) / kWidth, now.speed * std::cos(now.heading), 1e-5);
            EXPECT_NEAR((b.y - a.y) / kWidth, now.speed * std::sin(now.heading), 1e-5);
            EXPECT_NEAR(std::remainder(b.heading - a.heading, 2.0 * std::numbers::pi) / kWidth, now.yaw_rate, 1e-5);
            EXPECT_NEAR((b.speed - a.speed) / kWidth, now.acceleration, 1e-5);
        }
    }
}

TEST(Route, ALaneStaysItsOffsetFromTheLine)
{
    const Route route(parameters());
    for (int64_t t = 0; t < kLap; t += 1'111'111'111) {
        const Motion line = route.at(t);
        const Motion left = route.at(t, Lane{4.0, 1, 0.0});
        // to the left of where the line goes
        EXPECT_NEAR(left.x, line.x - 4.0 * std::sin(line.heading), 1e-9);
        EXPECT_NEAR(left.y, line.y + 4.0 * std::cos(line.heading), 1e-9);
        EXPECT_EQ(left.heading, line.heading);
    }
}

TEST(Route, OncomingTrafficGoesTheOtherWay)
{
    const Route  route(parameters());
    const Motion forth = route.at(0, Lane{0.0, 1, 0.25});
    const Motion back = route.at(0, Lane{0.0, -1, 0.25});
    EXPECT_NEAR(forth.x, back.x, 1e-9);
    EXPECT_NEAR(forth.y, back.y, 1e-9);
    EXPECT_NEAR(std::abs(std::remainder(forth.heading - back.heading, 2.0 * std::numbers::pi)), std::numbers::pi, 1e-9);
    EXPECT_NEAR(forth.speed, back.speed, 1e-9);
    EXPECT_NEAR(forth.yaw_rate, -back.yaw_rate, 1e-9);
}

TEST(Route, WhatMakesNoRoadIsRefused)
{
    auto p = parameters();
    p.lap_ns = 0;
    EXPECT_THROW(Route{p}, std::invalid_argument);
    p = parameters();
    p.speed_variation = 1.1;
    EXPECT_THROW(Route{p}, std::invalid_argument);
    p = parameters();
    p.speed_waves = 0;
    EXPECT_THROW(Route{p}, std::invalid_argument);
    p = parameters();
    p.x_cos.clear();  // a line that goes up and down
    EXPECT_THROW(Route{p}, std::invalid_argument);
    // the sharpest bend to the left has a radius of 34 m
    EXPECT_NO_THROW(Route(parameters()).checkLane(30.0));
    EXPECT_THROW(Route(parameters()).checkLane(40.0), std::invalid_argument);
}
