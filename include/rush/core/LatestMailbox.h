#pragma once
#include <atomic>
#include <mutex>

namespace rush::engine {
// Single producer, single consumer. Merge transient events under the same
// lock as the latest axes. Idle simulation ticks only read a cache line.
template<class T>
class LatestMailbox {
    std::mutex mutex_;
    T pending_{};
    std::atomic<bool> dirty_{false};
public:
    template<class Merge>
    void publish(Merge merge) {
        std::lock_guard lock(mutex_);
        merge(pending_);
        dirty_.store(true, std::memory_order_release);
    }

    bool consume(T& out) {
        if (!dirty_.load(std::memory_order_acquire)) return false;
        std::lock_guard lock(mutex_);
        out = pending_;
        pending_ = T{};
        dirty_.store(false, std::memory_order_relaxed);
        return true;
    }
};
}
