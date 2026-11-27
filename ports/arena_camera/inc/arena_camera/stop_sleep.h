#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stop_token>

namespace arena_camera {

/// Sleeps for @p duration, or until @p stop is requested.
/// @return False when the stop was requested.
inline bool sleepFor(std::stop_token stop, std::chrono::nanoseconds duration)
{
    std::mutex                  mutex;
    std::condition_variable_any wake;
    std::unique_lock            lock(mutex);
    wake.wait_for(lock, stop, duration, [] { return false; });
    return !stop.stop_requested();
}

}  // namespace arena_camera
