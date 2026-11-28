#include "robot_state_publisher/urdf_model.h"

#include <tinyxml2.h>

#include <cmath>
#include <deque>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>

namespace robot_state_publisher {

namespace {

Quaternion normalized(const Quaternion& q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  return {q.x / norm, q.y / norm, q.z / norm, q.w / norm};
}

Quaternion multiply(const Quaternion& a, const Quaternion& b)
{
  return {
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

/// @p q rotates @p v: `v + 2w (u x v) + 2 u x (u x v)` for the vector part u.
Vector3 rotate(const Quaternion& q, const Vector3& v)
{
  const Vector3 t{
    2.0 * (q.y * v.z - q.z * v.y),
    2.0 * (q.z * v.x - q.x * v.z),
    2.0 * (q.x * v.y - q.y * v.x)};
  return {
    v.x + q.w * t.x + (q.y * t.z - q.z * t.y),
    v.y + q.w * t.y + (q.z * t.x - q.x * t.z),
    v.z + q.w * t.z + (q.x * t.y - q.y * t.x)};
}

// ---- the XML of urdfdom ----

std::string attribute(const tinyxml2::XMLElement& element, const char* name)
{
  const char* value = element.Attribute(name);
  return value == nullptr ? std::string() : std::string(value);
}

/// The attribute @p name of @p element; urdfdom refuses an element without it.
std::string required(const tinyxml2::XMLElement& element, const char* name, const std::string& what)
{
  const char* value = element.Attribute(name);
  if (value == nullptr || *value == '\0') {
    throw UrdfError("urdf: " + what + " has no '" + name + "' attribute");
  }
  return value;
}

double number(const std::string& text, const std::string& what)
{
  std::istringstream in(text);
  double             value = 0.0;
  in >> value;
  if (in.fail() || !std::isfinite(value) || !(in >> std::ws).eof()) {
    throw UrdfError("urdf: " + what + " is not a number: '" + text + "'");
  }
  return value;
}

/// Three numbers, as `xyz="0 1 0"` and `rpy="0 0 1.57"`.
Vector3 vector3(const std::string& text, const std::string& what)
{
  std::istringstream in(text);
  Vector3            value;
  in >> value.x >> value.y >> value.z;
  const bool three = !in.fail() && (in >> std::ws).eof();
  if (!three || !std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z)) {
    throw UrdfError("urdf: " + what + " is not three numbers: '" + text + "'");
  }
  return value;
}

JointType jointType(const std::string& name, const std::string& type)
{
  if (type == "revolute") {
    return JointType::Revolute;
  }
  if (type == "continuous") {
    return JointType::Continuous;
  }
  if (type == "prismatic") {
    return JointType::Prismatic;
  }
  if (type == "floating") {
    return JointType::Floating;
  }
  if (type == "planar") {
    return JointType::Planar;
  }
  if (type == "fixed") {
    return JointType::Fixed;
  }
  throw UrdfError("urdf: joint '" + name + "' has no known type: '" + type + "'");
}

Joint parseJoint(const tinyxml2::XMLElement& element)
{
  Joint joint;
  joint.name = required(element, "name", "a joint");
  const std::string what = "joint '" + joint.name + "'";
  joint.type = jointType(joint.name, required(element, "type", what));

  const tinyxml2::XMLElement* parent = element.FirstChildElement("parent");
  const tinyxml2::XMLElement* child = element.FirstChildElement("child");
  if (parent == nullptr || child == nullptr) {
    throw UrdfError("urdf: " + what + " needs a <parent> and a <child>");
  }
  joint.parent_link = required(*parent, "link", what + " parent");
  joint.child_link = required(*child, "link", what + " child");

  if (const tinyxml2::XMLElement* origin = element.FirstChildElement("origin")) {
    if (!attribute(*origin, "xyz").empty()) {
      joint.parent_to_joint.position = vector3(attribute(*origin, "xyz"), what + " origin xyz");
    }
    if (!attribute(*origin, "rpy").empty()) {
      const Vector3 rpy = vector3(attribute(*origin, "rpy"), what + " origin rpy");
      joint.parent_to_joint.orientation = quaternionFromRpy(rpy.x, rpy.y, rpy.z);
    }
  }

  if (const tinyxml2::XMLElement* axis = element.FirstChildElement("axis")) {
    if (!attribute(*axis, "xyz").empty()) {
      const Vector3 v = vector3(attribute(*axis, "xyz"), what + " axis xyz");
      const double  length = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
      if (length < 1e-12) {
        throw UrdfError("urdf: " + what + " has a zero axis");
      }
      joint.axis = {v.x / length, v.y / length, v.z / length};
    }
  }

  if (const tinyxml2::XMLElement* mimic = element.FirstChildElement("mimic")) {
    Mimic m;
    m.joint_name = required(*mimic, "joint", what + " mimic");
    if (!attribute(*mimic, "multiplier").empty()) {
      m.multiplier = number(attribute(*mimic, "multiplier"), what + " mimic multiplier");
    }
    if (!attribute(*mimic, "offset").empty()) {
      m.offset = number(attribute(*mimic, "offset"), what + " mimic offset");
    }
    joint.mimic.push_back(std::move(m));
  }
  return joint;
}

}  // namespace

Quaternion quaternionFromRpy(double roll, double pitch, double yaw)
{
  const double phi = roll / 2.0;
  const double the = pitch / 2.0;
  const double psi = yaw / 2.0;
  return normalized(
    {std::sin(phi) * std::cos(the) * std::cos(psi) - std::cos(phi) * std::sin(the) * std::sin(psi),
     std::cos(phi) * std::sin(the) * std::cos(psi) + std::sin(phi) * std::cos(the) * std::sin(psi),
     std::cos(phi) * std::cos(the) * std::sin(psi) - std::sin(phi) * std::sin(the) * std::cos(psi),
     std::cos(phi) * std::cos(the) * std::cos(psi) + std::sin(phi) * std::sin(the) * std::sin(psi)});
}

Quaternion quaternionFromAxisAngle(const Vector3& axis, double angle)
{
  const double s = std::sin(angle / 2.0);
  return {axis.x * s, axis.y * s, axis.z * s, std::cos(angle / 2.0)};
}

Pose compose(const Pose& a, const Pose& b)
{
  const Vector3 rotated = rotate(a.orientation, b.position);
  return {
    {a.position.x + rotated.x, a.position.y + rotated.y, a.position.z + rotated.z},
    multiply(a.orientation, b.orientation)};
}

Pose Joint::pose(double position) const
{
  switch (this->type) {
    case JointType::Revolute:
    case JointType::Continuous:
      return compose(this->parent_to_joint, {{}, quaternionFromAxisAngle(this->axis, position)});
    case JointType::Prismatic:
      return compose(
        this->parent_to_joint,
        {{this->axis.x * position, this->axis.y * position, this->axis.z * position}, {}});
    case JointType::Floating:
    case JointType::Planar:
    case JointType::Fixed:
      break;
  }
  return this->parent_to_joint;
}

UrdfModel UrdfModel::parse(const std::string& xml)
{
  tinyxml2::XMLDocument document;
  if (document.Parse(xml.c_str(), xml.size()) != tinyxml2::XML_SUCCESS) {
    throw UrdfError(std::string("urdf: the document is not XML: ") + document.ErrorStr());
  }
  const tinyxml2::XMLElement* robot = document.FirstChildElement("robot");
  if (robot == nullptr) {
    throw UrdfError("urdf: no <robot> element");
  }

  UrdfModel model;
  model.name = required(*robot, "name", "the robot");

  std::set<std::string> links;
  for (const tinyxml2::XMLElement* link = robot->FirstChildElement("link"); link != nullptr;
       link = link->NextSiblingElement("link")) {
    const std::string name = required(*link, "name", "a link");
    if (!links.insert(name).second) {
      throw UrdfError("urdf: link '" + name + "' is defined twice");
    }
  }
  if (links.empty()) {
    throw UrdfError("urdf: no <link> element");
  }

  for (const tinyxml2::XMLElement* element = robot->FirstChildElement("joint"); element != nullptr;
       element = element->NextSiblingElement("joint")) {
    Joint joint = parseJoint(*element);
    if (links.count(joint.parent_link) == 0) {
      throw UrdfError("urdf: parent link '" + joint.parent_link + "' of joint '" + joint.name
                      + "' not found");
    }
    if (links.count(joint.child_link) == 0) {
      throw UrdfError("urdf: child link '" + joint.child_link + "' of joint '" + joint.name
                      + "' not found");
    }
    const std::string name = joint.name;
    if (!model.joints.emplace(name, std::move(joint)).second) {
      throw UrdfError("urdf: joint '" + name + "' is defined twice");
    }
  }

  // The tree: a link has at most one parent joint, and exactly one link has none.
  std::map<std::string, std::vector<std::string>> children;   // link -> its child joints
  std::set<std::string>                           hasParent;
  for (const auto& [name, joint] : model.joints) {
    if (!hasParent.insert(joint.child_link).second) {
      throw UrdfError("urdf: link '" + joint.child_link + "' has two parent joints");
    }
    children[joint.parent_link].push_back(name);
  }
  for (const std::string& link : links) {
    if (hasParent.count(link) != 0) {
      continue;
    }
    if (!model.root.empty()) {
      throw UrdfError("urdf: two root links found: '" + model.root + "' and '" + link + "'");
    }
    model.root = link;
  }
  if (model.root.empty()) {
    throw UrdfError("urdf: no root link found, the robot is not a tree");
  }

  // The segments of the KDL tree: what can be reached from the root link.
  std::deque<std::string> frontier{model.root};
  while (!frontier.empty()) {
    const std::string link = frontier.front();
    frontier.pop_front();
    const auto found = children.find(link);
    if (found == children.end()) {
      continue;
    }
    for (const std::string& name : found->second) {
      model.tree.push_back(name);
      frontier.push_back(model.joints.at(name).child_link);
    }
  }
  return model;
}

UrdfModel UrdfModel::load(const std::string& path)
{
  std::ifstream file(path);
  if (!file) {
    throw UrdfError("urdf: cannot read '" + path + "'");
  }
  const std::string xml{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  return parse(xml);
}

}  // namespace robot_state_publisher
