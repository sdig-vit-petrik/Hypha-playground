#pragma once

/// The processes of the simulator with their parameter files, stepped without a bus at the times a test names.

#include "soak_simulator/soak_lidar.h"
#include "soak_simulator/soak_simulator.h"

#include <hypha/testing.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kSecond = 1'000 * kMilli;
/// The time of the clock that the tests count from: the beginning of a round of both scenes.
constexpr int64_t kStart = 1'800'000'000 * kSecond;

constexpr const char* kOpenRoad = "open_road.toml";
constexpr const char* kCity = "city.toml";

inline std::string textOf(const std::string& path)
{
    std::ifstream     file(path);
    std::stringstream text;
    text << file.rdbuf();
    EXPECT_FALSE(text.str().empty()) << path;
    return text.str();
}

/// One text of a shipped file changed into another: in the file of the process, or else in its scene.
struct Change
{
    std::string from, to;
};

/// The shipped file of @p process with @p scene, and the first `from` of @p change replaced: written for the test.
inline std::string fileOf(const std::string& process, const std::string& scene, const Change& change = {})
{
    const std::string shipped = SOAK_SIMULATOR_CONFIG;
    const std::string test = testing::UnitTest::GetInstance()->current_test_info()->name();
    const auto        written = [&](std::string name, const std::string& content) {
        std::ranges::replace(name, '/', '_');
        const std::string path = (std::filesystem::path(SOAK_SIMULATOR_TEST_DIR) / name).string();
        std::ofstream(path) << content;
        return path;
    };
    const auto replaced = [](std::string text, const std::string& from, const std::string& to) {
        const auto at = text.find(from);
        EXPECT_NE(at, std::string::npos) << from;
        return at == std::string::npos ? text : text.replace(at, from.size(), to);
    };
    std::string text = textOf(shipped + "/" + process + ".toml");
    std::string included = shipped + "/" + scene;
    if (!change.from.empty() && text.find(change.from) != std::string::npos) {
        text = replaced(text, change.from, change.to);
    } else if (!change.from.empty()) {
        std::string changed = replaced(textOf(included), change.from, change.to);
        if (scene == kCity) {
            changed = replaced(changed, std::string("include = [\"") + kOpenRoad, "include = [\"" + shipped + "/" + kOpenRoad);  // no longer beside it
        }
        included = written(test + "_scene.toml", changed);
    }
    return written(test + "_" + process + ".toml", replaced(text, "include = [\"city.toml\"]", "include = [\"" + included + "\"]"));
}

/// One process.
template <typename Node>
struct Process
{
    explicit Process(const std::string& file) : configuration(file), harness(node)
    {
        configuration.reset();  // a process has one parameter file at a time, and the tests have two processes in one
    }

    /// The step at @p elapsed_ns after kStart.
    void step(int64_t elapsed_ns)
    {
        hypha::CycleTime time;
        time.now = hypha::Time::fromNanos(kStart + elapsed_ns);
        time.stamp = hypha::toRosTime(time.now);
        harness.step(node, time);
    }

    std::optional<hypha::ConfigContext> configuration;
    Node                                node;
    hypha::testing::StepHarness         harness;
};

/// The drive and its lidar.
struct Rig : Process<soak_simulator::SoakSimulator>
{
    explicit Rig(const std::string& scene = kOpenRoad, const Change& change = {})
        : Process(fileOf("soak_simulator", scene, change)), lidar(fileOf("soak_lidar", scene, change))
    {
    }

    void step(int64_t elapsed_ns)
    {
        this->Process::step(elapsed_ns);
        lidar.step(elapsed_ns);
    }

    Process<soak_simulator::SoakLidar> lidar;
};
