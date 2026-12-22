#pragma once

/// @file
/// FormationMpc: the solver of tools/slung_load/mpc.py, generated as C into solver/, and the model it is made of.

#include "slung_load/vehicle.h"

#include <array>

struct slung_load_ocp_solver_capsule;

namespace slung_load {

class FormationMpc
{
public:
  static constexpr int    kSteps = 40;
  static constexpr double kStep = 0.05;

  struct Knots
  {
    std::array<State, kSteps + 1> x;
    std::array<Input, kSteps>     u;
  };
  struct Solution
  {
    bool   ok{false};
    int    status{0};      ///< of acados; -1: an input was not finite, -2: the quadratic problem did not converge
    double seconds{0.0};
    Knots  knots;          ///< only when ok
  };

  FormationMpc();
  ~FormationMpc();
  FormationMpc(const FormationMpc&) = delete;
  FormationMpc& operator=(const FormationMpc&) = delete;

  /// The dynamics the solver was generated from.
  static State derivative(const State& x, const Input& u, const Outside& outside);
  /// The state after @p seconds with a constant input.
  static State advance(State x, const Input& u, double seconds, const Outside& outside);

  /// One real-time iteration from @p start along @p reference. The attitudes may have either sign.
  const Solution& solve(const State& start, const Knots& reference, const Outside& outside);
  /// Moves the last solution on by @p steps, as the first guess of the next: call it when they have passed.
  void shift(int steps);
  /// Forgets the last solution: the next starts from its reference.
  void reset();

private:
  void guess(const Knots& knots);

  slung_load_ocp_solver_capsule* capsule_;
  Solution                       solution_;
  bool                           fresh_{true};
};

}  // namespace slung_load
