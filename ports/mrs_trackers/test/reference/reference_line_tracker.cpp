// Upstream's LineTracker through the ROS shim of examples/mrs, driven by a scenario file and writing the
// TrackerCommand of every step: the reference of test/test_reference_comparison.cpp.
//
//   reference_line_tracker <parameter file> <scenario.csv> <out.csv>
//
// A row of the scenario is a step: time in nanoseconds, the UAV state (x y z yaw vx vy vz), an event and
// its numbers. The events are applied before the step, as the services of the control manager are, then
// the step runs the timers of the host and update() of the tracker (mrs::PluginHost::step).

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>

#include <mrs_host/plugin_host.h>
#include <mrs_msgs/DynamicsConstraintsSrv.h>
#include <mrs_msgs/ReferenceSrv.h>
#include <mrs_uav_managers/tracker.h>
#include <pluginlib/class_list_macros.h>
#include <ros/node_handle.h>
#include <std_srvs/Trigger.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

using mrs_uav_managers::Tracker;

struct Row
{
    int64_t             nanos;
    double              state[7];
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
        std::getline(fields, row.event, ',');
        while (std::getline(fields, field, ',')) {
            row.numbers.push_back(std::stod(field));
        }
        rows.push_back(row);
    }
    return rows;
}

mrs_msgs::UavState stateOf(const double (&s)[7])
{
    mrs_msgs::UavState state;
    state.header.frame_id = "uav1/world_origin";
    state.pose.position.x = s[0];
    state.pose.position.y = s[1];
    state.pose.position.z = s[2];
    state.pose.orientation.z = std::sin(s[3] / 2);
    state.pose.orientation.w = std::cos(s[3] / 2);
    state.velocity.linear.x = s[4];
    state.velocity.linear.y = s[5];
    state.velocity.linear.z = s[6];
    return state;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 4) {
        std::cerr << "usage: reference_line_tracker <parameter file> <scenario.csv> <out.csv>\n";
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

    auto private_handlers = std::make_shared<mrs_uav_managers::control_manager::PrivateHandlers_t>();
    private_handlers->loadConfigFile = [](const std::string&) {
        return true;
    };
    private_handlers->name_space = "line_tracker";
    private_handlers->runtime_name = "LineTracker";
    private_handlers->param_loader = std::make_unique<mrs_lib::ParamLoader>(ros::NodeHandle(nh, "line_tracker"), "LineTracker");

    std::unique_ptr<Tracker> tracker = mrs::PluginRegistry<Tracker>::create("mrs_uav_trackers/LineTracker");
    if (!tracker->initialize(ros::NodeHandle(nh, "line_tracker"), common_handlers, private_handlers)) {
        std::cerr << "the tracker did not initialize\n";
        return 1;
    }

    std::ofstream out(argv[3]);
    out.precision(17);

    std::optional<mrs_msgs::TrackerCommand> last;
    int                                     step = 0;

    for (const Row& row : readScenario(argv[2])) {

        const mrs_msgs::UavState state = stateOf(row.state);
        const auto&              n = row.numbers;

        // the events of the step: a service of the control manager, applied between two steps
        if (row.event == "activate") {
            tracker->activate(std::nullopt);
        } else if (row.event == "activate_last") {
            tracker->activate(last);
        } else if (row.event == "deactivate") {
            tracker->deactivate();
        } else if (row.event == "goto") {
            auto request = std::make_shared<mrs_msgs::ReferenceSrvRequest>();
            request->reference.position.x = n.at(0);
            request->reference.position.y = n.at(1);
            request->reference.position.z = n.at(2);
            request->reference.heading = n.at(3);
            tracker->setReference(mrs_msgs::ReferenceSrvRequest::ConstPtr(request));
        } else if (row.event == "hover") {
            tracker->hover(std_srvs::TriggerRequest::ConstPtr(std::make_shared<std_srvs::TriggerRequest>()));
        } else if (row.event == "constraints") {
            auto request = std::make_shared<mrs_msgs::DynamicsConstraintsSrvRequest>();
            request->constraints.horizontal_speed = n.at(0);
            request->constraints.horizontal_acceleration = n.at(1);
            request->constraints.vertical_ascending_speed = n.at(2);
            request->constraints.vertical_ascending_acceleration = n.at(3);
            request->constraints.heading_speed = n.at(4);
            tracker->setConstraints(mrs_msgs::DynamicsConstraintsSrvRequest::ConstPtr(request));
        } else if (row.event == "reset_static") {
            tracker->resetStatic();
        } else if (row.event != "none") {
            std::cerr << "unknown event '" << row.event << "'\n";
            return 2;
        }

        hypha::CycleTime time;
        time.now = hypha::Time::fromNanos(row.nanos);
        time.stamp = hypha::toRosTime(time.now);

        std::optional<mrs_msgs::TrackerCommand> cmd;
        host.step(time, [&] {
            cmd = tracker->update(state, mrs_uav_managers::Controller::ControlOutput{});
        });
        last = cmd;

        if (!cmd) {
            out << step << ",0\n";
        } else {
            out << step << ",1," << std::int64_t(cmd->header.stamp.secs) * 1'000'000'000 + cmd->header.stamp.nsecs << "," << cmd->position.x << ","
                << cmd->position.y << "," << cmd->position.z << "," << cmd->heading << "," << cmd->velocity.x << "," << cmd->velocity.y << ","
                << cmd->velocity.z << "," << cmd->heading_rate << "," << cmd->acceleration.x << "," << cmd->acceleration.y << ","
                << cmd->acceleration.z << "," << int(cmd->use_position_horizontal) << int(cmd->use_position_vertical) << int(cmd->use_heading)
                << int(cmd->use_heading_rate) << int(cmd->use_velocity_vertical) << int(cmd->use_velocity_horizontal) << int(cmd->use_acceleration)
                << "\n";
        }
        step++;
    }

    return 0;
}
