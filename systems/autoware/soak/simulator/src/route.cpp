#include "soak_simulator/route.h"

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

namespace soak_simulator {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

/// The places of a lap at which the shape of the line is checked.
constexpr int kPlaces = 3600;

/// The shortest line for a radian of the angle: below it the line has a cusp, or a lane beside it turns back on itself.
constexpr double kShortest = 0.1;

}  // namespace

Route::Route(Parameters parameters) : parameters_(std::move(parameters))
{
    if (parameters_.lap_ns <= 0) {
        throw std::invalid_argument("the time of a lap must be positive");
    }
    if (!(parameters_.speed_variation >= 0.0 && parameters_.speed_variation <= 1.0)) {
        throw std::invalid_argument("the variation of the speed must be from 0 to 1");
    }
    if (parameters_.speed_waves < 1) {
        throw std::invalid_argument("a lap has one slow place or more");
    }
    this->checkLane(0.0);
}

void Route::checkLane(double offset) const
{
    for (int place = 0; place < kPlaces; ++place) {
        const Line at = this->line(kTurn * place / kPlaces);
        // not finite is refused too
        if (!(at.length > kShortest && at.length - offset * at.turn > kShortest)) {
            throw std::invalid_argument("a lane " + std::to_string(offset) + " m beside the line of the road is not smooth at " +
                                        std::to_string(static_cast<double>(place) / kPlaces) + " of a lap");
        }
    }
}

Route::Line Route::line(double angle) const
{
    // the line and its first three derivatives by the angle
    double x[4] = {parameters_.center_x, 0.0, 0.0, 0.0};
    double y[4] = {parameters_.center_y, 0.0, 0.0, 0.0};
    const auto add = [angle](double (&sum)[4], const std::vector<double>& cosines, const std::vector<double>& sines) {
        for (size_t i = 0; i < std::max(cosines.size(), sines.size()); ++i) {
            const double k = static_cast<double>(i + 1);
            const double a = i < cosines.size() ? cosines[i] : 0.0;
            const double b = i < sines.size() ? sines[i] : 0.0;
            const double value = a * std::cos(k * angle) + b * std::sin(k * angle);
            const double slope = b * std::cos(k * angle) - a * std::sin(k * angle);
            sum[0] += value;
            sum[1] += k * slope;
            sum[2] -= k * k * value;
            sum[3] -= k * k * k * slope;
        }
    };
    add(x, parameters_.x_cos, parameters_.x_sin);
    add(y, parameters_.y_cos, parameters_.y_sin);

    const double squared = x[1] * x[1] + y[1] * y[1];
    const double along = x[1] * x[2] + y[1] * y[2];
    const double across = x[1] * y[2] - y[1] * x[2];
    Line at{};
    at.x = x[0];
    at.y = y[0];
    at.heading = std::atan2(y[1], x[1]);
    at.length = std::sqrt(squared);
    at.length_rate = along / at.length;
    at.turn = across / squared;
    at.turn_rate = (x[1] * y[3] - y[1] * x[3]) / squared - 2.0 * along * across / (squared * squared);
    return at;
}

Motion Route::at(int64_t elapsed_ns, const Lane& lane) const
{
    // The part of the lap, from whole nanoseconds: exact, whatever the number of laps before it.
    const int64_t period = parameters_.lap_ns * lane.every;
    int64_t       in_lap = elapsed_ns % period;
    if (in_lap < 0) {
        in_lap += period;
    }
    const double ego = static_cast<double>(in_lap) / static_cast<double>(period);
    const double unwrapped = lane.laps * ego + lane.phase;
    const double part = unwrapped - std::floor(unwrapped);
    const double part_rate = lane.laps / (static_cast<double>(period) * 1e-9);  // [1/s]

    // The angle goes round once a lap, slower and faster `speed_waves` times.
    const double wave = kTurn * parameters_.speed_waves;
    const double depth = lane.steady ? 0.0 : parameters_.speed_variation;
    const double angle = kTurn * (part + depth / wave * std::sin(wave * part));
    const double angle_rate = kTurn * (1.0 + depth * std::cos(wave * part)) * part_rate;
    const double angle_acceleration = -kTurn * depth * wave * std::sin(wave * part) * part_rate * part_rate;

    const Line   at = this->line(angle);
    const double length = at.length - lane.offset * at.turn;  // a lane inside a bend is shorter
    const double length_rate = at.length_rate - lane.offset * at.turn_rate;
    const double direction = lane.laps < 0 ? -1.0 : 1.0;

    Motion motion{};
    motion.x = at.x - lane.offset * std::sin(at.heading);
    motion.y = at.y + lane.offset * std::cos(at.heading);
    motion.heading = lane.laps < 0 ? std::remainder(at.heading + std::numbers::pi, kTurn) : at.heading;
    motion.speed = direction * angle_rate * length;
    motion.yaw_rate = angle_rate * at.turn;
    motion.acceleration = direction * (angle_acceleration * length + angle_rate * angle_rate * length_rate);
    return motion;
}

}  // namespace soak_simulator
