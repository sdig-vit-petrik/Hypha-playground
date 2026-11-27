#ifndef QUADRATIC_THRUST_MODEL_H
#define QUADRATIC_THRUST_MODEL_H

#include <cmath>

namespace mrs_lib
{

  namespace quadratic_throttle_model
  {

    struct motor_params_t
    {
      motor_params_t() = default;

      motor_params_t(int n_motors, double a, double b)
        : n_motors(n_motors), a(a), b(b), c(0), type(type_t::legacy), an(0), bn(0), cn(0)
      {}

      motor_params_t(int n_motors, double a, double b, double c)
        : n_motors(n_motors), a(a), b(b), c(c), type(type_t::full_quadratic), an(a * n_motors), bn(b * n_motors), cn(c * n_motors)
      {
        if (a < 1e-6)
          type = type_t::linear;
      }

      // hypha port: initialize(ParamLoader&) is deleted; the host reads the table `motor_params` (ControllerContext::read)
      // and calls the constructor above that its keys select (`c` present: the full quadratic model).

      int    n_motors;
      double a;
      double b;
      double c;
      enum class type_t
      {
        legacy,
        full_quadratic,
        linear,
      } type;

      // helper pre-computed constants
      double an;
      double bn;
      double cn;

    };

    // hypha port: the two functions are defined in src/quadratic_throttle_model/quadratic_throttle_model.cpp,
    // where their error messages have a module of their own (HYPHA_LOG_MODULE_INIT is per translation unit).
    double throttleToForce(const motor_params_t& motor_params, const double throttle);

    double forceToThrottle(const motor_params_t& motor_params, const double force);

  }  // namespace quadratic_throttle_model

}  // namespace mrs_lib

#endif  // QUADRATIC_THRUST_MODEL_H
