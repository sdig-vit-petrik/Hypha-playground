#pragma once

/// @file
/// HelloCycle: a cycle node at a fixed rate. Each step reads the newest value of `input`
/// and sends `input * gain` on `output`. Every topic and the gain come from the TOML file.
/// - input: Latest, required. Not usable means no output in that step.

#include <hypha/hypha.h>

#include <std_msgs/Float64.h>

namespace hello_cycle {

class HelloCycle final : public hypha::CycleNode
{
  public:
    using Float64 = std_msgs::Float64;

    Latest<Float64> input{*this, "input"};
    Output<Float64> output{*this, "output"};

    /// Reads the gain. The parameter file is loaded before the application is constructed,
    /// so a refused value stops the start with exit 78.
    HelloCycle()
        : gain_(hypha::config().required<double>("gain"))
    {
    }

    hypha::State step(const hypha::CycleTime& time) override
    {
        (void)time;
        if (!this->input.usable()) {
            return this->input.stale() ? hypha::degraded("the input is stale") : hypha::waiting("no input yet");
        }
        Float64 message;
        message.data = this->input->data * this->gain_;
        this->output.send(message);
        return hypha::ready();
    }

  private:
    double gain_;
};

}  // namespace hello_cycle
