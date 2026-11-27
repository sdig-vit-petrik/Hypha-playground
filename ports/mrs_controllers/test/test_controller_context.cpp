// The ControllerContext read from the parameter file: the production file of the host, and the values it refuses.

#include <mrs_uav_managers/controller_context.h>

#include <hypha/hypha.h>

#include <gtest/gtest.h>

#include <fstream>
#include <string>

namespace {

using mrs_uav_managers::ControllerContext;

const std::string kLegacyModel = "[motor_params]\na = 0.25\nb = 0.1\nn_motors = 4\n";

/// The context a file with `text` gives.
ControllerContext read(const std::string &text) {
  const std::string file = std::string(::testing::TempDir()) + "controller_context.toml";
  {
    std::ofstream out(file);
    out << text;
  }
  hypha::ConfigContext context(file);
  return ControllerContext::read(hypha::config());
}

std::string file(const std::string &uav = "uav_mass = 2.0\ng = 9.81\n", const std::string &model = kLegacyModel,
                 const std::string &modalities = "[hw_api_inputs]\nattitude_rate = true\n") {
  return uav + model + modalities;
}

TEST(ControllerContextRead, TheProductionFile) {

  hypha::ConfigContext configuration(CONTROL_HOST_CONFIG);
  const ControllerContext context = ControllerContext::read(hypha::config());

  EXPECT_EQ(context.mass, 2.0);
  EXPECT_EQ(context.g, 9.81);
  EXPECT_EQ(context.throttle_model.n_motors, 4);
  EXPECT_EQ(context.throttle_model.a, 0.248316);
  EXPECT_EQ(context.throttle_model.b, 0.0);
  EXPECT_EQ(context.throttle_model.type, mrs_lib::quadratic_throttle_model::motor_params_t::type_t::legacy);
  EXPECT_TRUE(context.control_output_modalities.attitude_rate);
  EXPECT_FALSE(context.control_output_modalities.attitude);
  EXPECT_FALSE(context.detailed_model_params.has_value());
}

TEST(ControllerContextRead, ACoefficientCSelectsTheFullQuadraticModel) {

  const ControllerContext context = read(file("uav_mass = 1.5\ng = 9.81\n", "[motor_params]\na = 8.0\nb = 1.0\nc = 0.1\nn_motors = 6\n"));

  EXPECT_EQ(context.mass, 1.5);
  EXPECT_EQ(context.throttle_model.type, mrs_lib::quadratic_throttle_model::motor_params_t::type_t::full_quadratic);
  EXPECT_EQ(context.throttle_model.n_motors, 6);
  EXPECT_EQ(context.throttle_model.an, 48.0);
  EXPECT_NEAR(context.throttle_model.cn, 0.6, 1e-15);
}

TEST(ControllerContextRead, AZeroQuadraticTermIsTheLinearModel) {

  const ControllerContext context = read(file("uav_mass = 1.5\ng = 9.81\n", "[motor_params]\na = 1e-9\nb = 1.0\nc = 0.1\nn_motors = 4\n"));

  EXPECT_EQ(context.throttle_model.type, mrs_lib::quadratic_throttle_model::motor_params_t::type_t::linear);
}

TEST(ControllerContextRead, EveryModalityIsRead) {

  const ControllerContext context = read(file("uav_mass = 2.0\ng = 9.81\n", kLegacyModel,
                                              "[hw_api_inputs]\nactuators = true\ncontrol_group = true\nattitude_rate = true\nattitude = true\n"
                                              "acceleration_hdg_rate = true\nacceleration_hdg = true\nvelocity_hdg_rate = true\nvelocity_hdg = true\nposition = true\n"));

  const auto &m = context.control_output_modalities;
  EXPECT_TRUE(m.actuators && m.control_group && m.attitude_rate && m.attitude && m.acceleration_hdg_rate && m.acceleration_hdg && m.velocity_hdg_rate &&
              m.velocity_hdg && m.position);
}

TEST(ControllerContextRead, NoModalityIsRefused) {
  EXPECT_THROW(read(file("uav_mass = 2.0\ng = 9.81\n", kLegacyModel, "[hw_api_inputs]\nattitude_rate = false\n")), hypha::ConfigError);
}

TEST(ControllerContextRead, AMassOrGravityThatIsNotPositiveIsRefused) {

  EXPECT_THROW(read(file("uav_mass = 0.0\ng = 9.81\n")), hypha::ParameterError);
  EXPECT_THROW(read(file("uav_mass = 2.0\ng = -9.81\n")), hypha::ParameterError);
}

TEST(ControllerContextRead, ABadThrottleModelIsRefused) {

  EXPECT_THROW(read(file("uav_mass = 2.0\ng = 9.81\n", "[motor_params]\na = 0.0\nb = 0.0\nn_motors = 4\n")), hypha::ParameterError);
  EXPECT_THROW(read(file("uav_mass = 2.0\ng = 9.81\n", "[motor_params]\na = 0.2\nb = 0.0\nn_motors = 0\n")), hypha::ParameterError);
  EXPECT_THROW(read(file("uav_mass = 2.0\ng = 9.81\n", "[motor_params]\na = 0.2\nb = 0.0\n")), hypha::ParameterError);
}

TEST(ControllerContextRead, AMissingMassIsRefused) {
  EXPECT_THROW(read(file("g = 9.81\n")), hypha::ParameterError);
}

}  // namespace
