#pragma once

/// @file
/// A system as it is deployed, for a test: its parameter files copied to a place of its own, and its programs as processes.

#include <gtest/gtest.h>

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

extern char** environ;

namespace deployment {

namespace fs = std::filesystem;

/// A bus of this run's own, and nothing from outside about the time.
inline void ownBus(const std::string& name)
{
  ASSERT_EQ(::setenv("HYPHA_DOMAIN", (name + "_" + std::to_string(::getpid())).c_str(), 1), 0);
  ASSERT_EQ(::unsetenv("HYPHA_OPEN_LOOP"), 0);
  ASSERT_EQ(::unsetenv("HYPHA_USE_SIM_TIME"), 0);
}

/// config/ copied for one run, with links to the directories beside it, so that the files' relative paths hold.
class Deployment
{
public:
  /// @param name of the run  @param source the directory of the system  @param beside directories that config/ refers to
  Deployment(const std::string& name, const fs::path& source, const std::vector<std::string>& beside)
    : root_(fs::temp_directory_path() / (name + "_" + std::to_string(::getpid())))
  {
    fs::create_directories(root_);
    fs::copy(source / "config", root_ / "config", fs::copy_options::recursive | fs::copy_options::overwrite_existing);
    for (const std::string& each : beside) {
      fs::create_directory_symlink(source / each, root_ / each);
    }
  }
  ~Deployment()
  {
    std::error_code ignored;
    fs::remove_all(root_, ignored);
  }
  fs::path config(const std::string& name) const
  {
    return root_ / "config" / name;
  }
  fs::path log(const std::string& name) const
  {
    return root_ / (name + ".log");
  }

  static std::string read(const fs::path& file)
  {
    std::ifstream     in(file);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
  }
  /// Replaces from the line that starts with @p from up to the one that starts with @p to (not included).
  void replace(const std::string& name, const std::string& from, const std::string& to, const std::string& with)
  {
    std::string  text = read(this->config(name));
    const size_t begin = text.find("\n" + from);
    const size_t end = begin == std::string::npos ? begin : text.find("\n" + to, begin + 1);
    ASSERT_NE(end, std::string::npos) << name << " has no '" << from << "' followed by '" << to << "'";
    text.replace(begin + 1, end - begin, with);
    std::ofstream(this->config(name)) << text;
  }

private:
  fs::path root_;
};

/// The processes of one run. Whatever happens, they end with it.
class Processes
{
public:
  bool open_loop{false};

  Processes() = default;
  Processes(const Processes&) = delete;
  Processes& operator=(const Processes&) = delete;
  ~Processes()
  {
    for (const auto& [name, pid] : children_) {
      ::kill(pid, SIGTERM);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    for (const auto& [name, pid] : children_) {
      int status = 0;
      while (::waitpid(pid, &status, WNOHANG) == 0) {
        if (std::chrono::steady_clock::now() > deadline) {
          ::kill(pid, SIGKILL);
          ::waitpid(pid, &status, 0);
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }

  bool start(const std::string& name, const char* binary, const fs::path& config, const fs::path& log, bool sim_time)
  {
    std::vector<std::string> variables;
    for (char** entry = environ; *entry != nullptr; ++entry) {
      const std::string variable = *entry;
      if (!variable.starts_with("HYPHA_USE_SIM_TIME=") && !variable.starts_with("HYPHA_OPEN_LOOP=")) {
        variables.push_back(variable);
      }
    }
    if (sim_time) {
      variables.emplace_back("HYPHA_USE_SIM_TIME=1");
    }
    if (open_loop) {
      variables.emplace_back("HYPHA_OPEN_LOOP=1");
    }
    std::vector<char*> envp;
    for (std::string& variable : variables) {
      envp.push_back(variable.data());
    }
    envp.push_back(nullptr);

    const std::string          file = config.string();
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_addopen(&actions, 1, log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    posix_spawn_file_actions_adddup2(&actions, 1, 2);
    char* const argv[] = {const_cast<char*>(binary), const_cast<char*>(file.c_str()), nullptr};
    pid_t       pid = 0;
    const int   spawned = posix_spawn(&pid, binary, &actions, nullptr, argv, envp.data());
    posix_spawn_file_actions_destroy(&actions);
    if (spawned == 0) {
      children_.emplace_back(name, pid);
    }
    return spawned == 0;
  }

  /// Ends one at once, as a crash does.
  void kill(const std::string& name)
  {
    const auto child = std::ranges::find(children_, name, &std::pair<std::string, pid_t>::first);
    ::kill(child->second, SIGKILL);
    ::waitpid(child->second, nullptr, 0);
    children_.erase(child);
  }

  /// The name of one that has ended, or nothing.
  std::string ended() const
  {
    for (const auto& [name, pid] : children_) {
      siginfo_t info{};
      // WNOWAIT: the destructor still reaps it
      if (::waitid(P_PID, static_cast<id_t>(pid), &info, WEXITED | WNOHANG | WNOWAIT) == 0 && info.si_pid != 0) {
        return name;
      }
    }
    return {};
  }

private:
  std::vector<std::pair<std::string, pid_t>> children_;
};

}  // namespace deployment
