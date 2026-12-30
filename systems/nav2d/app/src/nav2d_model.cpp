/// nav2d_model: publishes the URDF of the robot, once, as the latched text on /robot_description, for a viewer (the
/// 3D panel of Foxglove draws the model from it). robot_state_publisher reads the same file for the transforms; ROS
/// had a parameter for it, and Hypha has no parameter server to read from.
#include <hypha/hypha.h>
#include <hypha_log/hypha_log.h>

#include <std_msgs/String.h>

#include <fstream>
#include <sstream>

namespace {

class ModelPublisher final : public hypha::CycleNode
{
public:
  ModelPublisher()
  {
    const std::string file = hypha::config().required<std::string>("urdf_file", hypha::constraints::nonempty());
    std::ifstream in(file);
    if (!in) {
      throw hypha::ConfigError("nav2d_model: cannot open " + file);
    }
    std::ostringstream text;
    text << in.rdbuf();
    model_.data = text.str();
    this->setRate(hypha::Hz(1.0));
  }

  hypha::Output<std_msgs::String> robot_description{*this, "robot_description", hypha::latched, hypha::maxPayloadDynamic(256 * 1024)};

  hypha::State step(const hypha::CycleTime&) override
  {
    if (!sent_) {
      robot_description.send(model_);
      sent_ = true;
      HYPHA_LOG_INFO("Published the model: {} bytes", model_.data.size());
    }
    return hypha::ready();
  }

private:
  std_msgs::String model_;
  bool sent_{false};
};

}  // namespace

int main(int argc, char** argv)
{
  return hypha::runNode<ModelPublisher>(argc, argv, "nav2d_model");
}
