#pragma once

// A parameter file for one test, as upstream's launch files set the parameters of one test:
// the URDF, the node's own parameters and the ports of config/robot_state_publisher.toml.

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace rsp_test {

class ParameterFile
{
  public:
    /// @param urdf a file of this directory (RSP_TEST_DIR), or the XML text of a robot
    /// @param parameters root keys of the TOML file, such as `use_tf_static = false`
    explicit ParameterFile(const std::string& urdf, const std::string& parameters = "")
    {
        static int counter = 0;
        this->directory_ = std::filesystem::temp_directory_path()
                         / ("rsp_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(this->directory_);
        std::string urdfPath = std::string(RSP_TEST_DIR) + "/" + urdf;
        if (urdf.starts_with('<')) {
            urdfPath = (this->directory_ / "robot.urdf").string();
            std::ofstream(urdfPath) << urdf;
        }
        this->path_ = (this->directory_ / "parameters.toml").string();
        std::ofstream(this->path_)
            << "urdf_file = \"" << urdfPath << "\"\n"
            << parameters << "\n"
            << "[ports.inputs.joint_states]\ntopic = \"/joint_states\"\nsilence_ms = 20\n"
            << "[ports.outputs.tf]\ntopic = \"/tf\"\n"
            << "[ports.outputs.tf_static]\ntopic = \"/tf_static\"\n";
    }

    ~ParameterFile()
    {
        std::error_code ignored;
        std::filesystem::remove_all(this->directory_, ignored);
    }

    ParameterFile(const ParameterFile&) = delete;
    ParameterFile& operator=(const ParameterFile&) = delete;

    const std::string& path() const
    {
        return this->path_;
    }

  private:
    std::filesystem::path directory_;
    std::string           path_;
};

/// A robot with a fixed joint, a moving one and a mimic of it.
inline const char* const kArm = R"(<robot name="arm">
  <link name="base"/><link name="mount"/><link name="upper"/><link name="lower"/>
  <joint name="mount_joint" type="fixed">
    <parent link="base"/><child link="mount"/><origin xyz="0 0 0.5"/>
  </joint>
  <joint name="shoulder" type="revolute">
    <parent link="mount"/><child link="upper"/><origin xyz="1 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="upper"/><child link="lower"/><origin xyz="1 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
    <mimic joint="shoulder" multiplier="2" offset="0.5"/>
  </joint>
</robot>)";

}  // namespace rsp_test
