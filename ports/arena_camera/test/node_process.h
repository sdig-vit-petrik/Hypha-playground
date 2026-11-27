#pragma once

// The node of this port as a process, with its output in a file, for the tests on a bus. It ends
// by itself, or when stop() sends SIGINT, which ends the run as Ctrl-C does.

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <string>
#include <thread>

extern char** environ;

class NodeProcess
{
  public:
    NodeProcess(const std::string& program, const std::string& config, const std::string& output)
    {
        posix_spawn_file_actions_t files;
        posix_spawn_file_actions_init(&files);
        posix_spawn_file_actions_addopen(&files, 1, output.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&files, 1, 2);
        // The node gets the default SIGINT disposition, whatever the test inherited.
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        sigset_t interrupt;
        sigemptyset(&interrupt);
        sigaddset(&interrupt, SIGINT);
        posix_spawnattr_setsigdefault(&attributes, &interrupt);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);
        char* argv[] = {const_cast<char*>(program.c_str()), const_cast<char*>(config.c_str()), nullptr};
        this->running = posix_spawn(&this->pid, program.c_str(), &files, &attributes, argv, environ) == 0;
        posix_spawnattr_destroy(&attributes);
        posix_spawn_file_actions_destroy(&files);
    }

    ~NodeProcess() { this->stop(); }

    /// @return True while the node runs. Once it has ended, its exit status is in exitCode().
    bool alive()
    {
        if (!this->running) {
            return false;
        }
        int status = 0;
        if (waitpid(this->pid, &status, WNOHANG) == this->pid) {
            this->running = false;
            this->exitCode = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        }
        return this->running;
    }

    void interrupt() { kill(this->pid, SIGINT); }

    /// Ends the node as Ctrl-C does, and waits up to 10 s.
    void stop()
    {
        if (!this->alive()) {
            return;
        }
        this->interrupt();
        for (int waited = 0; waited < 100 && this->alive(); ++waited) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (this->running) {
            kill(this->pid, SIGKILL);
            waitpid(this->pid, nullptr, 0);
            this->running = false;
        }
    }

    int exitCode = -1;

  private:
    pid_t pid = 0;
    bool  running = false;
};
