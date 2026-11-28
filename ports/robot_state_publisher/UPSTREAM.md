# Upstream: robot_state_publisher

| | |
|---|---|
| URL | https://github.com/ros/robot_state_publisher.git |
| Branch | `noetic-devel` (the newest ROS 1 branch) |
| Commit | `85ed2140a0966f492a038d47f222f593047760c3`, 2025-04-10, subject `1.15.3` |
| Package version | 1.15.3 (`package.xml`) |
| Clone | `.upstream/robot_state_publisher` (full clone, read-only) |

## Files taken

Copied from the commit with the licence headers kept, then edited.

| Upstream file | Upstream lines | In the port |
|---|---|---|
| `src/robot_state_publisher.cpp` | 180 | `src/robot_state_publisher.cpp`: `addChildren` (the walk of the tree into the moving and the fixed segments, the floating joint skipped), `prefix_frame`, and the two publish functions, which now return the transforms (`transforms`, `fixedTransforms`) in place of sending them |
| `include/robot_state_publisher/robot_state_publisher.h` | 102 | `inc/robot_state_publisher/robot_state_publisher.h`: the class (without the broadcasters and the KDL segments) and `SegmentPair` (a `Joint` in place of a `KDL::Segment`) |
| `src/joint_state_listener.cpp` | 175 | `src/joint_state_listener.cpp`: `callbackJointState` and `callbackFixedJoint` (the throttle per joint, `ignore_timestamp`, the mimic joints, the move backwards in time, the 30 s warning), `publish_frequency`, `listener_queue_size`, `use_tf_static`, `tf_prefix` |
| `include/robot_state_publisher/joint_state_listener.h` | 94 | `inc/robot_state_publisher/joint_state_listener.h`: the node, a `hypha::CycleNode` |
| `src/robot_state_publisher_node.cpp` | 79 | `src/robot_state_publisher_node.cpp`: `main` is one `hypha::runNode` call; reading the model and finding the mimic joints moved to the constructor of `JointStateListener` |
| `test/test_one_link.cpp` + `.launch` + `one_link.urdf` | 107 + 8 + 3 | re-expressed in `test/test_robot_state_publisher.cpp` and `test_robot_state_publisher_step.cpp` (`ARobotOfOneLink...`); the URDF is `test/one_link.urdf` |
| `test/test_two_links_fixed_joint.cpp` + `.launch` + `.urdf` | 108 + 10 + 10 | re-expressed in `test/test_robot_state_publisher.cpp`, `..._step.cpp` and `..._bus.cpp`; the URDF is `test/two_links_fixed_joint.urdf` |
| `test/test_two_links_moving_joint.cpp` + `.launch` + `.urdf` | 118 + 9 + 10 | re-expressed in the same three files; the URDF is `test/two_links_moving_joint.urdf` |
| `test/test_frames_and_slashes.cpp` + `.launch` + `.urdf` | 135 + 197 + 77 | re-expressed in `test/test_robot_state_publisher.cpp` (`TheFrameNamesOfUpstreamsSlashAndPrefixCases`): the eight `tf_prefix` cases of the launch file, with their expected names; the URDF is `test/frames_and_slashes.urdf` |
| `test/test_joint_states_bag.cpp` + `.launch` + `pr2.urdf` + `joint_states_indexed.bag` | 113 + 10 + 3132 + (bag) | re-expressed in `test/test_robot_state_publisher_step.cpp` (`ThePr2OfUpstreamsBag...`): the bag cannot be played here, so `test/pr2_joint_states.h` holds its last `JointState` (decoded from the bag, 1598 messages, joint_states at 307.536 s), and the lookups and values are those of the test, its EPS too. The URDF is `test/pr2.urdf`, unchanged |
| `test/test_subclass.cpp` + `.launch` | 110 + 6 | not taken: it tests that `RobotStatePublisher` and `JointStateListener` can be derived from, to read `model_` and `use_tf_static_`. The node has accessors (`statePublisher()`, `usingTfStatic()`) instead |
| `test/test_default_constructor.cpp` + `.launch` | 70 + 6 | not taken: it tests the default constructor of `JointStateListener` with no model, which a node that needs its model does not have |
| `CMakeLists.txt`, `package.xml`, `CHANGELOG.rst`, `doc.dox` | | not taken |

Not in the upstream, written for the port:

| Port file | What |
|---|---|
| `inc/robot_state_publisher/urdf_model.h`, `src/urdf_model.cpp` | The part of urdfdom (`urdf::Model`) and `kdl_parser` that the publisher uses, over tinyxml2: the joints below the root link, `<origin>`, `<axis>`, `<mimic>`, and the pose of a joint at a position. See below |
| `test/test_urdf_model.cpp` | Its unit tests |
| `test/parameter_file.h` | The parameter file each test writes (the parameters that upstream's launch files set) |

## How the port differs

- **The model.** Upstream reads the ROS parameter `robot_description` (the URDF text) and builds a
  `KDL::Tree` with urdfdom and `kdl_parser`. The port reads the URDF file named by the key
  `urdf_file` (a relative path is resolved against the directory of the parameter file) with
  `UrdfModel`. `KDL::Segment::pose(q)` is `F * Rot(axis, q)` for a revolute or continuous joint
  and `F * Trans(axis * q)` for a prismatic one, with `F` the `<origin>` of the joint: that is
  `Joint::pose`. A planar joint is a fixed segment (KDL has no planar joint) and a floating joint
  has none, as upstream. `UrdfModel` is stricter than urdfdom in one place and more lenient in
  another: it refuses a zero `<axis>` (KDL divides by its norm), and does not require the `<limit>`
  of a revolute or prismatic joint (the publisher does not use it). It refuses what urdfdom
  refuses otherwise (no or two root links, two parents, a link or joint twice, an unknown link or
  type, a malformed number).
- **The node.** Upstream is a subscription and a timer. The port is one `hypha::CycleNode` that
  steps on each sample of `joint_states` (a trigger, `newestOnly` as `listener_queue_size = 1`) and,
  after the `silence_ms` of that input without one, in a fallback step: the timer. The input is
  `advisory`, so a robot that sends no joint states is not unhealthy. `silence_ms` is the interval
  of the timer in `use_tf_static = false`.
- **Static transforms.** The fixed joints are sent once, in the first step, on an `Output` with
  the `latched` option: a late subscriber gets them, as from a `tf2_ros::StaticTransformBroadcaster`.
  Upstream's oneshot timer fires one publish interval after the start; the first step of the
  port is the first sample or the first fallback step, which is after `silence_ms`.
- **Time.** `ros::Time::now()` is the time of the step (`CycleTime::now`): under simulated time
  that is the time of the sample that stepped it. The check "moved backwards in time" compares
  the time of the steps; under simulated time `/clock` going back ends the run (`ClockRewound`)
  before that, so it matters on host time, where the wall clock can be set back.
- **Nothing to send.** A message of no transform is not sent: `tf2_ros::TransformBroadcaster`
  sends an empty `TFMessage` for an empty vector, a `JointState` of no known joint and a robot of
  one link give one there. `hypha::StaticTransformBroadcaster` sends nothing for an empty vector either.
- **Pool.** `/tf` and `/tf_static` carry the largest message a step can send, every transform of
  the tree, as `maxPayloadDynamic`; the policy of the topic is `hypha::tfQos` as for every reader.
- **Not taken.** The `tf_prefix` search of the closest namespace (`searchParam`): `tf_prefix` is
  one key of the parameter file. The warning for a `JointState` older than 30 s and the one for
  an unknown joint are throttled as upstream, with `HYPHA_LOG_WARN_THROTTLE`.

## Licence, as the source states it

- `package.xml`: `<license>BSD</license>`.
- File headers: "Software License Agreement (BSD License)", copyright (c) 2008, Willow Garage,
  Inc., on all five source files of the package; `/* Author: Wim Meeussen */`. The port keeps the
  header of each file it takes unchanged.
- No `LICENSE` file in the repository.
- `src/urdf_model.cpp` and `inc/robot_state_publisher/urdf_model.h` are new code, not a copy of
  urdfdom or `kdl_parser`: they carry no upstream header.
