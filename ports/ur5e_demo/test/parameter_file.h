#pragma once

// A parameter file for one test: the shipped file of config/ with a few keys changed. The
// include resolves its relative paths against its own directory, so the model and the chain
// are found as they are in a deployment.

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace ur5e_test {

class ParameterFile
{
  public:
    /// @param shipped the parameter file of config/ to start from
    /// @param overrides root keys that replace the file's (`loop = false`), and tables that
    ///        merge into it, in TOML
    ParameterFile(const std::string& shipped, const std::string& overrides)
    {
        static int counter = 0;
        this->path_ = (std::filesystem::temp_directory_path()
                       / ("ur5e_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + ".toml"))
                          .string();
        std::ofstream(this->path_) << "include = [\"" << shipped << "\"]\n" << overrides << "\n";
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

}  // namespace ur5e_test
