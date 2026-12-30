#pragma once

/// @file
/// The gain of a formation at rest, without a plan: the one that a Design ends with, but found in some milliseconds. Slow motion needs no more: a HoverTable
/// takes formations along a way, a gain for each, and what lies between in proportion.

#include "slung_load/whole_reference.h"

#include <functional>
#include <memory>
#include <vector>

namespace slung_load::whole {

struct HoverGain
{
  Eigen::Matrix<double, kU, kX> x;
  Eigen::Matrix<double, kU, kP> d;
  /// Of the closed loop: the largest size of an eigenvalue per step of kDesignStep. Below one it comes back.
  double                        slowest;
};

/// For a large load under the jets of those who carry it. Against those of the loop: a load that turns to and fro is worth stopping, and so is an aircraft that rocks. And what
/// shakes it is over in a tenth of a second: whoever takes it to last throws the aircraft against a gust that is gone.
inline Weights sailWeights()
{
  Weights w;
  w.load_tilt = 0.1, w.load_rate = 0.2, w.uav_v = 0.3, w.uav_rate = 0.7, w.force_time = 0.3;
  return w;
}

/// @throws std::runtime_error if nothing holds it.
HoverGain hoverGain(const Slopes& slopes, const Weights& weights);

/// A way through formations at rest.
class HoverTable : public Reference
{
public:
  struct Stop
  {
    double  time;
    Knot    knot;
    Unknown base{};  ///< that this rest takes for granted: what the jets press on the load with
  };
  /// @param stops  in the order of time, at least one; so near to each other that a straight line between two is good enough
  /// @throws std::invalid_argument for stops out of order, std::runtime_error for one that nothing holds.
  HoverTable(const Vehicle& vehicle, std::vector<Stop> stops, const Weights& weights = {});

  Knot           at(double time) const override;
  Gain           gainAt(double time, double gentle = 0) const override;
  const Model&   model() const override { return model_; }
  const Unknown& base(double time) const override;

private:
  /// The stop before a time, and how far it is to the next one, from 0 to 1.
  std::pair<size_t, double> place(double time) const;

  Model             model_;
  std::vector<Stop> stops_;
  std::vector<Gain> sharp_, gentle_;
};

}  // namespace slung_load::whole
