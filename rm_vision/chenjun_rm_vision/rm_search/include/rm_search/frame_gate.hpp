#pragma once
#include <cmath>
#include <cstdint>
#include <mutex>
namespace rm_search {
// Synchronizes control callbacks with acquisition/decode workers. Uses CLOCK_MONOTONIC seconds.
class FrameGate {
 public:
  explicit FrameGate(double now, double max_age = .2) : resumed_at_(now), max_age_(max_age) {}
  void set_enabled(bool value, double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (value != enabled_) {
      enabled_ = value;
      resumed_at_ = now;
      ++generation_;
    }
  }
  uint64_t generation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return generation_;
  }
  bool accept(double capture, double now, uint64_t generation) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_ && generation == generation_ && std::isfinite(capture) &&
           capture > resumed_at_ && capture <= now && now - capture <= max_age_;
  }
 private:
  mutable std::mutex mutex_;
  bool enabled_{false};
  uint64_t generation_{0};
  double resumed_at_, max_age_;
};
}
