// The detailed model of the UAV that the tests give to the controller for the two lowest modalities
// (control group, actuators), shared by the tests of the port and the reference executable, so that both
// fly the same UAV: the mixer and the inertia of an X500-like quadrotor. Numbers of a test, not of a platform.

#ifndef MRS_CONTROLLERS_TEST_DETAILED_MODEL_H
#define MRS_CONTROLLERS_TEST_DETAILED_MODEL_H

#include <Eigen/Dense>

namespace test_model
{

/// motors = mixer * (roll, pitch, yaw, throttle); an X quadrotor, all four motors carry the throttle.
inline Eigen::MatrixXd controlGroupMixer() {
  Eigen::MatrixXd mixer(4, 4);
  // clang-format off
  mixer <<  0.25, -0.25,  0.25, 1.0,
           -0.25,  0.25,  0.25, 1.0,
            0.25,  0.25, -0.25, 1.0,
           -0.25, -0.25, -0.25, 1.0;
  // clang-format on
  return mixer;
}

inline Eigen::Matrix3d inertia() {
  return Eigen::Vector3d(0.0217, 0.0217, 0.04).asDiagonal();
}

}  // namespace test_model

#endif
