// Upstream's FailsafeController through the ROS shim of examples/mrs, driven by a scenario file and writing the
// control output of every step: the reference of test/test_reference_comparison.cpp.
//
//   reference_failsafe_controller <parameter file> <modality> <scenario.csv> <out.csv>
//
// A row of the scenario is a step: time in nanoseconds, the UAV state (quaternion x y z w, angular velocity x y z),
// the orientation of the hardware API that arrives before the step (a flag and a quaternion), an event and its
// numbers. The events are applied inside the step, as the services of the control manager are, then the step
// calls updateActive() or updateInactive() of the controller (mrs::PluginHost::step runs the subscribers,
// the hooks and the timers of the host before its body).

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>
#include <hypha/testing.h>

#include <geometry_msgs/QuaternionStamped.h>
#include <mrs_host/plugin_host.h>
#include <mrs_msgs/DynamicsConstraintsSrv.h>
#include <mrs_uav_managers/controller.h>
#include <pluginlib/class_list_macros.h>
#include <ros/node_handle.h>

#include "detailed_model.h"
#include "output_numbers.h"

#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

using mrs_uav_managers::Controller;

struct Row
{
    int64_t             nanos;
    double              state[7];
    bool                has_orientation;
    double              orientation[4];
    std::string         event;
    std::vector<double> numbers;
};

std::vector<Row> readScenario(const std::string& path)
{
    std::ifstream    file(path);
    std::vector<Row> rows;
    std::string      line;
    while (std::getline(file, line)) {
        std::stringstream fields(line);
        std::string       field;
        Row               row{};
        std::getline(fields, field, ',');
        row.nanos = std::stoll(field);
        for (double& value : row.state) {
            std::getline(fields, field, ',');
            value = std::stod(field);
        }
        std::getline(fields, field, ',');
        row.has_orientation = field == "1";
        for (double& value : row.orientation) {
            std::getline(fields, field, ',');
            value = std::stod(field);
        }
        std::getline(fields, row.event, ',');
        while (std::getline(fields, field, ',')) {
            row.numbers.push_back(std::stod(field));
        }
        rows.push_back(row);
    }
    return rows;
}

mrs_uav_managers::control_manager::ControlOutputModalities_t modalitiesOf(const std::string& name)
{
    mrs_uav_managers::control_manager::ControlOutputModalities_t m;
    if (name == "actuators") {
        m.actuators = true;
    } else if (name == "control_group") {
        m.control_group = true;
    } else if (name == "attitude_rate") {
        m.attitude_rate = true;
    } else if (name == "attitude") {
        m.attitude = true;
    } else if (name == "acceleration_hdg_rate") {
        m.acceleration_hdg_rate = true;
    } else if (name == "acceleration_hdg") {
        m.acceleration_hdg = true;
    } else if (name == "velocity_hdg_rate") {
        m.velocity_hdg_rate = true;
    } else if (name == "velocity_hdg") {
        m.velocity_hdg = true;
    } else if (name == "position") {
        m.position = true;
    } else {
        throw std::invalid_argument("unknown modality '" + name + "'");
    }
    return m;
}

mrs_msgs::UavState stateOf(const double (&s)[7])
{
    mrs_msgs::UavState state;
    state.header.frame_id = "uav1/world_origin";
    state.pose.position.z = 2.0;
    state.pose.orientation.x = s[0];
    state.pose.orientation.y = s[1];
    state.pose.orientation.z = s[2];
    state.pose.orientation.w = s[3];
    state.velocity.angular.x = s[4];
    state.velocity.angular.y = s[5];
    state.velocity.angular.z = s[6];
    return state;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 5) {
        std::cerr << "usage: reference_failsafe_controller <parameter file> <modality> <scenario.csv> <out.csv>\n";
        return 2;
    }

    hypha::ConfigContext configuration(argv[1]);

    hypha::Cycle    cycle("reference");
    mrs::PluginHost host(cycle, "reference", "/uav1/control_manager");
    ros::NodeHandle nh(host, "/uav1/control_manager");

    auto common_handlers = std::make_shared<mrs_uav_managers::control_manager::CommonHandlers_t>();
    common_handlers->uav_name = "uav1";
    common_handlers->parent_nh = nh;
    common_handlers->scope_timer.enabled = false;
    {
        // what ControlManager::initialize() loads for the controllers
        mrs_lib::ParamLoader loader(nh, "ControlManager");
        double               mass = 0.0;
        loader.loadParam("uav_mass", mass);
        loader.loadParam("g", common_handlers->g);
        common_handlers->throttle_model.initialize(loader);
        if (!loader.loadedSuccessfully()) {
            std::cerr << "the manager's parameters did not load\n";
            return 1;
        }
        common_handlers->getMass = [mass] {
            return mass;
        };
    }
    common_handlers->control_output_modalities = modalitiesOf(argv[2]);

    mrs_uav_managers::control_manager::DetailedModelParams_t model;
    model.control_group_mixer = test_model::controlGroupMixer();
    model.force_torque_mixer = Eigen::MatrixXd::Zero(4, 4);
    model.inertia = test_model::inertia();
    model.prop_radius = 0.15;
    model.arm_length = 0.25;
    model.body_height = 0.1;
    common_handlers->detailed_model_params = model;

    auto private_handlers = std::make_shared<mrs_uav_managers::control_manager::PrivateHandlers_t>();
    private_handlers->loadConfigFile = [](const std::string&) {
        return true;
    };
    private_handlers->name_space = "failsafe_controller";
    private_handlers->runtime_name = "FailsafeController";
    private_handlers->param_loader = std::make_unique<mrs_lib::ParamLoader>(ros::NodeHandle(nh, "failsafe_controller"), "FailsafeController");

    std::unique_ptr<Controller> controller = mrs::PluginRegistry<Controller>::create("mrs_uav_controllers/FailsafeController");
    if (!controller->initialize(ros::NodeHandle(nh, "failsafe_controller"), common_handlers, private_handlers)) {
        std::cerr << "the controller did not initialize\n";
        return 1;
    }

    // the subscriber of the controller to hw_api/orientation is a port of the host's cycle; the harness sets what it holds
    hypha::Latest<geometry_msgs::QuaternionStamped>& orientation_port = host.latest<geometry_msgs::QuaternionStamped>("/uav1/hw_api/orientation");
    hypha::testing::StepHarness                      harness(cycle);

    std::ofstream out(argv[4]);
    out.precision(17);

    bool active = false;
    int  step = 0;

    for (const Row& row : readScenario(argv[3])) {

        const mrs_msgs::UavState state = stateOf(row.state);
        const auto&              n = row.numbers;

        if (row.has_orientation) {
            geometry_msgs::QuaternionStamped message;
            message.quaternion.x = row.orientation[0];
            message.quaternion.y = row.orientation[1];
            message.quaternion.z = row.orientation[2];
            message.quaternion.w = row.orientation[3];
            harness.set(orientation_port, message);
        }

        hypha::CycleTime time;
        time.now = hypha::Time::fromNanos(row.nanos);
        time.stamp = hypha::toRosTime(time.now);

        int  activation = -1;
        auto output = mrs_uav_managers::Controller::ControlOutput{};

        harness.step(
            [&](const hypha::CycleTime& t) {
                host.step(t, [&] {
                    if (row.event == "activate" || row.event == "activate_without_output") {
                        mrs_uav_managers::Controller::ControlOutput last;
                        if (row.event == "activate") {
                            mrs_msgs::HwApiAttitudeRateCmd cmd;
                            cmd.throttle = 0.5;
                            last.control_output = cmd;
                            last.diagnostics.mass_estimator = n.at(0) != 0.0;
                            last.diagnostics.mass_difference = n.at(1);
                        }
                        const bool success = controller->activate(last);
                        activation = success ? 1 : 0;
                        active = success;
                    } else if (row.event == "deactivate") {
                        controller->deactivate();
                        active = false;
                    } else if (row.event == "constraints") {
                        auto request = std::make_shared<mrs_msgs::DynamicsConstraintsSrvRequest>();
                        request->constraints.roll_rate = n.at(0);
                        request->constraints.pitch_rate = n.at(1);
                        request->constraints.yaw_rate = n.at(2);
                        controller->setConstraints(mrs_msgs::DynamicsConstraintsSrvRequest::ConstPtr(request));
                    } else if (row.event != "none") {
                        throw std::invalid_argument("unknown event '" + row.event + "'");
                    }

                    mrs_msgs::TrackerCommand tracker_command;
                    if (active) {
                        output = controller->updateActive(state, tracker_command);
                    } else {
                        controller->updateInactive(state, tracker_command);
                    }
                });
                return hypha::ready();
            },
            time);

        const output_numbers::Row result = output_numbers::rowOf(output);

        out << step << "," << activation << "," << (result.has_output ? 1 : 0) << "," << result.modality << "," << result.controller;
        for (const double value : result.numbers) {
            out << "," << value;
        }
        out << "\n";
        step++;
    }

    return 0;
}
