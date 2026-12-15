#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

namespace livox_hap {

// The bounded FIFO between threads the node does not run (push) and the step of the node that
// owns the outputs (tryPop). It carries one of several kinds of message, in arrival order. Each
// kind has its own depth: a kind at its depth drops its oldest message, so a burst of lidar
// packets never pushes the IMU samples out. One mutex guards every member. The pushing thread
// rings the node's bell after a push; the queue knows nothing of it.
template <typename... Kinds>
class Handover
{
  public:
    using Item = std::variant<Kinds...>;

    explicit Handover(std::size_t depth) : depth_(depth)
    {
        if (depth == 0U) {
            throw std::invalid_argument("Handover depth must be at least 1");
        }
    }

    // Any thread. Never waits.
    // @return True when the kind was at its depth and its oldest message was dropped.
    bool push(Item item)
    {
        bool displaced = false;
        {
            const std::lock_guard<std::mutex> lock(this->mutex_);
            const std::size_t                 kind = item.index();
            const bool                        full = this->queued_[kind] >= this->depth_;
            if (full) {
                const auto oldest = std::ranges::find_if(
                    this->items_, [kind](const Item& queued) { return queued.index() == kind; }
                );
                this->items_.erase(oldest);
                --this->queued_[kind];
                ++this->dropped_;
                displaced = true;
            }
            this->items_.push_back(std::move(item));
            ++this->queued_[kind];
        }
        return displaced;
    }

    // The step. Never waits.
    // @return The oldest message, or empty when none is queued.
    //
    // GCC 15 reports the move of the item's vector as maybe uninitialised when the item is the
    // IMU sample, the other alternative of the variant, which has no vector: it has not.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
    std::optional<Item> tryPop()
    {
        const std::lock_guard<std::mutex> lock(this->mutex_);
        if (this->items_.empty()) {
            return std::nullopt;
        }
        std::optional<Item> item(std::move(this->items_.front()));
        this->items_.pop_front();
        --this->queued_[item->index()];
        return item;
    }
#pragma GCC diagnostic pop

    // Messages queued now, all kinds together.
    std::size_t pending() const
    {
        const std::lock_guard<std::mutex> lock(this->mutex_);
        return this->items_.size();
    }

    // Messages dropped because their kind was at its depth, all kinds together.
    std::size_t dropped() const
    {
        const std::lock_guard<std::mutex> lock(this->mutex_);
        return this->dropped_;
    }

  private:
    std::size_t                               depth_;
    mutable std::mutex                        mutex_;
    std::deque<Item>                          items_;
    std::array<std::size_t, sizeof...(Kinds)> queued_{};
    std::size_t                               dropped_ = 0U;
};

}  // namespace livox_hap
