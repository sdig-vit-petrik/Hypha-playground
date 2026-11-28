// The last JointState of upstream's test/joint_states_indexed.bag (the PR2 at the end of the
// recording, joint_states at stamp 307.536000000), the state upstream's test_joint_states_bag
// reads its expected transforms at. Generated from the bag; the mimic joints are in it as the
// PR2 driver sent them.

#pragma once

#include <sensor_msgs/JointState.h>

namespace pr2_fixture {

inline sensor_msgs::JointState lastJointState()
{
  sensor_msgs::JointState state;
  state.header.stamp.secs = 307;
  state.header.stamp.nsecs = 536000000;
  state.name = {
      "fl_caster_rotation_joint",
      "fl_caster_l_wheel_joint",
      "fl_caster_r_wheel_joint",
      "fr_caster_rotation_joint",
      "fr_caster_l_wheel_joint",
      "fr_caster_r_wheel_joint",
      "bl_caster_rotation_joint",
      "bl_caster_l_wheel_joint",
      "bl_caster_r_wheel_joint",
      "br_caster_rotation_joint",
      "br_caster_l_wheel_joint",
      "br_caster_r_wheel_joint",
      "torso_lift_joint",
      "head_pan_joint",
      "head_tilt_joint",
      "laser_tilt_mount_joint",
      "r_shoulder_pan_joint",
      "r_shoulder_lift_joint",
      "r_upper_arm_roll_joint",
      "r_elbow_flex_joint",
      "r_forearm_roll_joint",
      "r_wrist_flex_joint",
      "r_wrist_roll_joint",
      "r_gripper_float_joint",
      "r_gripper_l_finger_joint",
      "r_gripper_r_finger_joint",
      "r_gripper_l_finger_tip_joint",
      "r_gripper_r_finger_tip_joint",
      "r_gripper_joint",
      "l_shoulder_pan_joint",
      "l_shoulder_lift_joint",
      "l_upper_arm_roll_joint",
      "l_elbow_flex_joint",
      "l_forearm_roll_joint",
      "l_wrist_flex_joint",
      "l_wrist_roll_joint",
      "l_gripper_float_joint",
      "l_gripper_l_finger_joint",
      "l_gripper_r_finger_joint",
      "l_gripper_l_finger_tip_joint",
      "l_gripper_r_finger_tip_joint",
      "l_gripper_joint",
  };
  state.position = {
      -0.001609666971489787,
      0.036722660064697266,
      0.02863121032714844,
      0.008460044860839844,
      0.02515888214111328,
      0.040982723236083984,
      -0.010025613009929657,
      0.04381608963012695,
      0.030700206756591793,
      0.009554386138916016,
      0.035604000091552734,
      0.043944358825683594,
      -0.00044585314100737273,
      -0.0010504638776183128,
      1.0463461875915527,
      -0.7831298112869263,
      -0.0011148916091769934,
      0.00058746337890625,
      -0.0001888140686787665,
      -0.08166266977787018,
      -5.410665835370309e-06,
      0.3665351867675781,
      -1.6559646610398622e-05,
      0.0,
      0.040114213427233564,
      0.040114213427233564,
      0.040114213427233564,
      0.040114213427233564,
      0.007321394426145499,
      -0.0010982831008732319,
      0.0006113052368164062,
      -0.00033902606810443103,
      -0.08094903826713562,
      -8.034274651436135e-05,
      0.3645200729370117,
      -8.277378583449165e-06,
      0.0,
      0.024008040702486994,
      0.024008040702486994,
      0.024008040702486994,
      0.024008040702486994,
      0.004384388255733437,
  };
  return state;
}

}  // namespace pr2_fixture
