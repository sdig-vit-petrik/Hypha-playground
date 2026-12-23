#include "soak_simulator/terrain.h"

#include "soak_simulator/route.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace soak_simulator {

Terrain::Terrain(const Parameters& parameters, const Area& area, const std::function<bool(double, double)>& raised) : parameters_(parameters)
{
    if (!(parameters.hill_height >= 0.0 && parameters.hill_length > 1.0 && parameters.kerb >= 0.0)) {
        throw std::invalid_argument("hills have a length, and hills and kerbs a height that is not negative");
    }
    if (!(area.x_max - area.x_min > CELL && area.y_max - area.y_min > CELL && area.x_max - area.x_min < 5000.0 && area.y_max - area.y_min < 5000.0)) {
        throw std::invalid_argument("the ground is a rectangle of at most 5 km");
    }
    x_min_ = area.x_min;
    y_min_ = area.y_min;
    columns_ = static_cast<size_t>((area.x_max - area.x_min) / CELL) + 2;
    rows_ = static_cast<size_t>((area.y_max - area.y_min) / CELL) + 2;
    heights_.reserve(columns_ * rows_);
    std::vector<double> along_x(columns_);
    for (size_t column = 0; column < columns_; ++column) {
        along_x[column] = this->hill(x_min_ + static_cast<double>(column) * CELL);
    }
    for (size_t row = 0; row < rows_; ++row) {
        const double y = y_min_ + static_cast<double>(row) * CELL;
        const double along_y = this->hill(y);
        for (size_t column = 0; column < columns_; ++column) {
            const double kerb = raised(x_min_ + static_cast<double>(column) * CELL, y) ? parameters_.kerb : 0.0;
            heights_.push_back(static_cast<float>(along_x[column] + along_y + kerb));
        }
    }
}

double Terrain::hill(double at) const
{
    return parameters_.hill_height / 2.0 * std::sin(2.0 * std::numbers::pi * at / parameters_.hill_length);
}

double Terrain::height(double x, double y) const
{
    if (this->flat()) {
        return 0.0;
    }
    const double column = std::clamp((x - x_min_) / CELL, 0.0, static_cast<double>(columns_ - 1) - 1e-6);
    const double row = std::clamp((y - y_min_) / CELL, 0.0, static_cast<double>(rows_ - 1) - 1e-6);
    const auto   left = static_cast<size_t>(column);
    const auto   low = static_cast<size_t>(row);
    const double u = column - static_cast<double>(left);
    const double v = row - static_cast<double>(low);
    const float* at = &heights_[low * columns_ + left];
    return (1.0 - v) * ((1.0 - u) * at[0] + u * at[1]) + v * ((1.0 - u) * at[columns_] + u * at[columns_ + 1]);
}

Attitude Terrain::attitude(const Motion& motion) const
{
    if (this->flat()) {
        return {0.0, 0.0, 0.0};
    }
    const double wave = 2.0 * std::numbers::pi / parameters_.hill_length;
    const double slope_x = parameters_.hill_height / 2.0 * wave * std::cos(wave * motion.x);
    const double slope_y = parameters_.hill_height / 2.0 * wave * std::cos(wave * motion.y);
    const double ahead = slope_x * std::cos(motion.heading) + slope_y * std::sin(motion.heading);
    const double left = slope_y * std::cos(motion.heading) - slope_x * std::sin(motion.heading);
    const double pitch = -std::atan(ahead);
    return {this->hill(motion.x) + this->hill(motion.y), pitch, std::atan(left * std::cos(pitch))};
}

GroundView::GroundView(const Terrain& terrain, const Motion& ego)
{
    if (terrain.flat()) {
        return;
    }
    const Attitude attitude = terrain.attitude(ego);
    terrain_ = &terrain;
    x_ = ego.x;
    y_ = ego.y;
    cosine_ = std::cos(ego.heading);
    sine_ = std::sin(ego.heading);
    z_ = attitude.z;
    ahead_ = -std::tan(attitude.pitch);
    left_ = std::tan(attitude.roll) / std::cos(attitude.pitch);
}

double GroundView::height(double x, double y) const
{
    if (terrain_ == nullptr) {
        return 0.0;
    }
    return terrain_->height(x_ + cosine_ * x - sine_ * y, y_ + sine_ * x + cosine_ * y) - (z_ + ahead_ * x + left_ * y);
}

}  // namespace soak_simulator
