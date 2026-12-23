#include "slung_load/formation_mpc.h"

#include <acados_c/external_function_interface.h>
#include <acados_c/ocp_nlp_interface.h>
#include <acados_solver_slung_load_ocp.h>
#include <slung_load_mpc_model/slung_load_mpc_model.h>

#include <algorithm>
#include <cmath>
#include <new>
#include <stdexcept>
#include <vector>

namespace slung_load {

namespace {

static_assert(SLUNG_LOAD_OCP_NX == kStates && SLUNG_LOAD_OCP_NU == kInputs && SLUNG_LOAD_OCP_N == FormationMpc::kSteps);

// The state as the cost has it: the attitude's error, of three entries, in the place of the attitude.
constexpr int kOutputs = kStates - 1;
constexpr int kCables = 13;  // the entries of the state before the cables

/// The wanted outputs at a knot. In the cost the cables are ordered by kind: all directions, then all rates, and so on.
Eigen::Matrix<double, kOutputs, 1> outputs(const State& x)
{
  Eigen::Matrix<double, kOutputs, 1> y;
  y << part(x, at::position), Vec3::Zero(), part(x, at::velocity), part(x, at::body_rate), Eigen::Matrix<double, 40, 1>::Zero();
  for (int i = 0; i < kUavs; ++i) {
    y.segment<3>(kCables - 1 + 3 * i) = part(x, at::cable(i));
    y.segment<3>(kCables + 11 + 3 * i) = part(x, at::cable_rate(i));
    y.segment<3>(kCables + 23 + 3 * i) = part(x, at::cable_acceleration(i));
    y[kCables + 35 + i] = x[at::tension(i)];
  }
  return y;
}

using Parameters = Eigen::Matrix<double, SLUNG_LOAD_OCP_NP, 1>;

Parameters parameters(const State& wanted, const Outside& outside)
{
  static_assert(SLUNG_LOAD_OCP_NP == 8);
  Parameters p;
  p << wanted.segment<4>(at::attitude), outside.load_mass, outside.wind;
  return p;
}

/// Gives @p x the sign of its attitude that is nearest to @p last: q and -q are one attitude.
void align(State& x, const State& last)
{
  if (x.segment<4>(at::attitude).dot(last.segment<4>(at::attitude)) < 0) {
    x.segment<4>(at::attitude) *= -1;
  }
}

}  // namespace

FormationMpc::FormationMpc() : capsule_(slung_load_ocp_acados_create_capsule())
{
  if (capsule_ == nullptr) {
    throw std::bad_alloc();
  }
  if (slung_load_ocp_acados_create(capsule_) != 0) {
    slung_load_ocp_acados_free_capsule(capsule_);
    throw std::runtime_error("the solver of the MPC cannot be created");
  }
}

FormationMpc::~FormationMpc()
{
  slung_load_ocp_acados_free(capsule_);
  slung_load_ocp_acados_free_capsule(capsule_);
}

State FormationMpc::derivative(const State& x, const Input& u, const Outside& outside)
{
  struct Work
  {
    std::vector<int>    integers;
    std::vector<double> reals;
    Work()
    {
      int arguments = 0, results = 0, integer = 0, real = 0;
      slung_load_mpc_expl_ode_fun_work(&arguments, &results, &integer, &real);
      integers.resize(integer + 1);
      reals.resize(real + 1);
    }
  };
  static thread_local Work work;
  State         result;
  const Parameters p = parameters(State::Zero(), outside);  // the wanted attitude is for the cost alone
  const double* arguments[8] = {x.data(), u.data(), p.data()};
  double*       results[8] = {result.data()};
  slung_load_mpc_expl_ode_fun(arguments, results, work.integers.data(), work.reals.data(), nullptr);
  return result;
}

State FormationMpc::advance(State x, const Input& u, double seconds, const Outside& outside)
{
  const int    count = std::max(1, static_cast<int>(std::ceil(seconds / kStep - 1e-6)));
  const double dt = seconds / count;
  for (int i = 0; i < count; ++i) {
    const State k1 = derivative(x, u, outside);
    const State k2 = derivative(x + dt / 2 * k1, u, outside);
    const State k3 = derivative(x + dt / 2 * k2, u, outside);
    const State k4 = derivative(x + dt * k3, u, outside);
    x += dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    normalize(x);
  }
  return x;
}

void FormationMpc::reset()
{
  slung_load_ocp_acados_reset(capsule_, 1, 1, 0, 0);
  fresh_ = true;
}

void FormationMpc::guess(const Knots& knots)
{
  ocp_nlp_config* config = slung_load_ocp_acados_get_nlp_config(capsule_);
  ocp_nlp_dims*   dims = slung_load_ocp_acados_get_nlp_dims(capsule_);
  ocp_nlp_in*     in = slung_load_ocp_acados_get_nlp_in(capsule_);
  ocp_nlp_out*    out = slung_load_ocp_acados_get_nlp_out(capsule_);
  for (int k = 0; k <= kSteps; ++k) {
    ocp_nlp_out_set(config, dims, out, in, k, "x", const_cast<double*>(knots.x[k].data()));
    if (k < kSteps) {
      ocp_nlp_out_set(config, dims, out, in, k, "u", const_cast<double*>(knots.u[k].data()));
    }
  }
}

void FormationMpc::shift(int steps)
{
  if (fresh_ || steps <= 0) {
    return;
  }
  if (steps >= kSteps) {
    reset();
    return;
  }
  Knots& knots = solution_.knots;
  for (int k = 0; k <= kSteps; ++k) {
    knots.x[k] = knots.x[std::min(k + steps, kSteps)];
    if (k < kSteps) {
      knots.u[k] = knots.u[std::min(k + steps, kSteps - 1)];
    }
  }
  guess(knots);
}

const FormationMpc::Solution& FormationMpc::solve(const State& start, const Knots& reference, const Outside& outside)
{
  solution_.ok = false;
  solution_.seconds = 0.0;
  const auto finite = [](const auto& all) { return std::ranges::all_of(all, [](const auto& v) { return v.allFinite(); }); };
  if (!start.allFinite() || !std::isfinite(outside.load_mass) || !outside.wind.allFinite() || !finite(reference.x) || !finite(reference.u)) {
    solution_.status = -1;
    return solution_;
  }
  State x0 = start;
  if (!fresh_) {
    align(x0, solution_.knots.x[0]);
  }
  Knots wanted = reference;
  align(wanted.x[0], x0);
  for (int k = 1; k <= kSteps; ++k) {
    align(wanted.x[k], wanted.x[k - 1]);
  }
  if (fresh_) {
    guess(wanted);
  }

  ocp_nlp_config* config = slung_load_ocp_acados_get_nlp_config(capsule_);
  ocp_nlp_dims*   dims = slung_load_ocp_acados_get_nlp_dims(capsule_);
  ocp_nlp_in*     in = slung_load_ocp_acados_get_nlp_in(capsule_);
  ocp_nlp_out*    out = slung_load_ocp_acados_get_nlp_out(capsule_);
  ocp_nlp_solver* solver = slung_load_ocp_acados_get_nlp_solver(capsule_);
  for (int k = 0; k <= kSteps; ++k) {
    Eigen::Matrix<double, kOutputs + kInputs, 1> y;
    y << outputs(wanted.x[k]), k < kSteps ? wanted.u[k] : Input::Zero();
    ocp_nlp_cost_model_set(config, dims, in, k, "yref", y.data());
    slung_load_ocp_acados_update_params(capsule_, k, parameters(wanted.x[k], outside).data(), SLUNG_LOAD_OCP_NP);
  }
  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "lbx", x0.data());
  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "ubx", x0.data());

  solution_.status = slung_load_ocp_acados_solve(capsule_);
  ocp_nlp_get(solver, "time_tot", &solution_.seconds);
  int quadratic = 0;
  ocp_nlp_get(solver, "qp_status", &quadratic);
  if (solution_.status == 0 && quadratic != 0) {
    solution_.status = -2;  // acados goes on with what it has when the iterations run out
  }
  Knots& knots = solution_.knots;
  for (int k = 0; k <= kSteps; ++k) {
    ocp_nlp_out_get(config, dims, out, k, "x", knots.x[k].data());
    if (k < kSteps) {
      ocp_nlp_out_get(config, dims, out, k, "u", knots.u[k].data());
    }
  }
  solution_.ok = solution_.status == 0 && finite(knots.x) && finite(knots.u);
  if (solution_.ok) {
    fresh_ = false;
  } else {
    reset();
  }
  return solution_;
}

}  // namespace slung_load
