#include <mrs_uav_managers/controller_context.h>

namespace mrs_uav_managers
{

ControllerContext ControllerContext::read(const hypha::ConfigView &config) {

  const auto positive = hypha::constraints::positive();

  ControllerContext context;

  context.mass = config.required<double>("uav_mass", positive);
  context.g    = config.required<double>("g", positive);

  // the throttle model: `c` selects the full quadratic model, as upstream's initialize() did by loading it
  const int    n_motors = static_cast<int>(config.required<int64_t>("motor_params.n_motors", hypha::constraints::range(1, 64)));
  const double a        = config.required<double>("motor_params.a", positive);
  const double b        = config.required<double>("motor_params.b", hypha::constraints::finite());

  if (const std::optional<double> c = config.optional<double>("motor_params.c", hypha::constraints::finite())) {
    context.throttle_model = mrs_lib::quadratic_throttle_model::motor_params_t(n_motors, a, b, *c);
  } else {
    context.throttle_model = mrs_lib::quadratic_throttle_model::motor_params_t(n_motors, a, b);
  }

  ControlOutputModalities &modalities = context.control_output_modalities;

  modalities.actuators             = config.optional<bool>("hw_api_inputs.actuators", false);
  modalities.control_group         = config.optional<bool>("hw_api_inputs.control_group", false);
  modalities.attitude_rate         = config.optional<bool>("hw_api_inputs.attitude_rate", false);
  modalities.attitude              = config.optional<bool>("hw_api_inputs.attitude", false);
  modalities.acceleration_hdg_rate = config.optional<bool>("hw_api_inputs.acceleration_hdg_rate", false);
  modalities.acceleration_hdg      = config.optional<bool>("hw_api_inputs.acceleration_hdg", false);
  modalities.velocity_hdg_rate     = config.optional<bool>("hw_api_inputs.velocity_hdg_rate", false);
  modalities.velocity_hdg          = config.optional<bool>("hw_api_inputs.velocity_hdg", false);
  modalities.position              = config.optional<bool>("hw_api_inputs.position", false);

  const bool none = !(modalities.actuators || modalities.control_group || modalities.attitude_rate || modalities.attitude || modalities.acceleration_hdg_rate ||
                      modalities.acceleration_hdg || modalities.velocity_hdg_rate || modalities.velocity_hdg || modalities.position);

  if (none) {
    throw hypha::ConfigError("hw_api_inputs: the hardware API accepts no modality");
  }

  return context;
}

}  // namespace mrs_uav_managers
