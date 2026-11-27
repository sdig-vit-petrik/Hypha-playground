#pragma once

// A parameter file of a test: the text of a TOML file, written under the build directory.

#include <fstream>
#include <string>

#ifndef ARENA_TEST_WORK_DIR
#error "ARENA_TEST_WORK_DIR names the directory the tests write their parameter files to"
#endif

inline std::string writeConfig(const std::string& name, const std::string& text)
{
    const std::string path = std::string(ARENA_TEST_WORK_DIR) + "/" + name + ".toml";
    std::ofstream(path) << text;
    return path;
}
