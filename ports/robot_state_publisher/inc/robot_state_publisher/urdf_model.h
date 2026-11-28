#pragma once

/// @file
/// UrdfModel: the kinematic tree of a URDF, as robot_state_publisher reads it.
///
/// Upstream builds it with urdfdom (`urdf::Model`) and `kdl_parser` (`KDL::Tree`). The port
/// needs only what the publisher takes from them: the joints of the tree below the root link,
/// each with the pose of its child link in its parent link at a joint position, and the
/// `<mimic>` of a joint. This is that, with no dependency but an XML reader (tinyxml2).
///
/// Tier 2 (application) code: Hypha knows nothing of URDF.

#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace robot_state_publisher {

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// A unit quaternion.
struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

/// A rigid transform: the pose of a frame in its parent.
struct Pose
{
  Vector3    position;
  Quaternion orientation;
};

/// The rotation of URDF `rpy`: fixed axes, `Rz(yaw) * Ry(pitch) * Rx(roll)` (urdfdom).
Quaternion quaternionFromRpy(double roll, double pitch, double yaw);

/// The rotation by @p angle about the unit @p axis.
Quaternion quaternionFromAxisAngle(const Vector3& axis, double angle);

/// @p a then @p b: `a * b`, the pose of the frame @p b describes in the frame @p a is in.
Pose compose(const Pose& a, const Pose& b);

/// The URDF joint types of urdfdom.
enum class JointType
{
  Revolute,
  Continuous,
  Prismatic,
  Floating,
  Planar,
  Fixed
};

/// `<mimic joint= multiplier= offset=/>`: the joint follows @p joint_name at
/// `position * multiplier + offset`.
struct Mimic
{
  std::string joint_name;
  double      multiplier{1.0};
  double      offset{0.0};
};

struct Joint
{
  std::string name;
  JointType   type{JointType::Fixed};
  std::string parent_link;
  std::string child_link;
  Pose        parent_to_joint;       ///< `<origin>`: the joint frame in the parent link frame
  Vector3     axis{1.0, 0.0, 0.0};   ///< unit, in the joint frame (the `<axis>` default is x)
  std::vector<Mimic> mimic;          ///< empty or one

  /// Whether the child link moves with the joint position: what KDL calls a joint that is
  /// not `Joint::None`. A fixed, planar or floating joint does not.
  bool moves() const
  {
    return this->type == JointType::Revolute || this->type == JointType::Continuous
        || this->type == JointType::Prismatic;
  }

  /// The pose of the child link in the parent link at joint position @p position (rad or m;
  /// ignored unless moves()): what `KDL::Segment::pose()` gives for the segment of this joint.
  Pose pose(double position) const;
};

class UrdfError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct UrdfModel
{
  std::string name;
  std::string root;                         ///< the link that is no joint's child
  std::map<std::string, Joint> joints;      ///< by name: `urdf::Model::joints_`
  /// The joints below the root link, parents before children: the segments of the KDL tree.
  /// A joint of `joints` that cannot be reached from the root link is not in it.
  std::vector<std::string> tree;

  /// @throws UrdfError for a document urdfdom would refuse: no `<robot name>`, a link or joint
  ///         without a name, a duplicate, a joint of unknown type or with an unknown link, a
  ///         link with two parents, no root link or two, a malformed `xyz`, `rpy` or number.
  static UrdfModel parse(const std::string& xml);

  /// parse() of the file @p path. @throws UrdfError when it cannot be read.
  static UrdfModel load(const std::string& path);
};

}  // namespace robot_state_publisher
