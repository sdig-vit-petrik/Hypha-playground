#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace hesai_lidar {

// The bounded FIFO between the vendor SDK's threads (push) and the worker that owns the
// publishers (pop). Shape of CloudHandover in examples/sensor_pipeline/src/cloud_processor.cpp:
// one mutex guards every member, one condition variable wakes the worker.
template <typename T>
class Handover
{
  public:
    explicit Handover(std::size_t depth) : depth_(depth)
    {
        if (depth == 0U) {
            throw std::invalid_argument("Handover depth must be at least 1");
        }
    }

    // Any SDK thread. Never waits: a full queue drops its oldest item and counts it.
    void push(T item)
    {
        {
            const std::lock_guard<std::mutex> lock(this->mutex_);
            const bool                        full = this->items_.size() >= this->depth_;
            if (full) {
                this->items_.pop_front();
                ++this->dropped_;
            }
            this->items_.push_back(std::move(item));
        }
        this->wake_.notify_one();
    }

    // Worker. Waits for an item. Empty only once stop() was called and the queue is drained.
    std::optional<T> pop()
    {
        std::unique_lock<std::mutex> lock(this->mutex_);
        while (this->items_.empty()) {
            if (this->stopping_) {
                return std::nullopt;
            }
            this->wake_.wait(lock);
        }
        T item = std::move(this->items_.front());
        this->items_.pop_front();
        return item;
    }

    // Any thread. The worker drains what is queued, then its pop() returns empty.
    void stop()
    {
        {
            const std::lock_guard<std::mutex> lock(this->mutex_);
            this->stopping_ = true;
        }
        this->wake_.notify_all();
    }

    // Items dropped because the queue was full.
    std::size_t dropped() const
    {
        const std::lock_guard<std::mutex> lock(this->mutex_);
        return this->dropped_;
    }

  private:
    std::size_t             depth_;
    mutable std::mutex      mutex_;
    std::condition_variable wake_;
    std::deque<T>           items_;
    std::size_t             dropped_ = 0U;
    bool                    stopping_ = false;
};

}  // namespace hesai_lidar
