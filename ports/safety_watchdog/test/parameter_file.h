#pragma once

// A parameter file for one test: the shipped file with a few keys changed. The include resolves its
// relative path against its own directory.

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace safety_watchdog_test {

class ParameterFile
{
  public:
    /// @param base the parameter file to start from
    /// @param overrides root keys that replace the file's, and tables that merge into it, in TOML
    ParameterFile(const std::string& base, const std::string& overrides)
    {
        static int counter = 0;
        this->path_ = (std::filesystem::temp_directory_path()
                       / ("safety_watchdog_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + ".toml"))
                          .string();
        std::ofstream(this->path_) << "include = [\"" << base << "\"]\n" << overrides << "\n";
    }

    ~ParameterFile()
    {
        std::error_code ignored;
        std::filesystem::remove(this->path_, ignored);
    }

    ParameterFile(const ParameterFile&) = delete;
    ParameterFile& operator=(const ParameterFile&) = delete;

    const std::string& path() const
    {
        return this->path_;
    }

  private:
    std::string path_;
};

}  // namespace safety_watchdog_test
