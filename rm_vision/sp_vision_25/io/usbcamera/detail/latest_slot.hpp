#pragma once
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <utility>

namespace sp_camera {
// One pending value; producers replace stale work rather than queueing latency.
template<class T> class LatestSlot {
 public:
  void push(T value) {
    { std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) return;
      value_ = std::move(value);
    }
    cv_.notify_one();
  }
  bool pop(T & value, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!cv_.wait_for(lock, timeout, [this] { return closed_ || value_.has_value(); })) return false;
    if (!value_) return false;
    value = std::move(*value_); value_.reset(); return true;
  }
  void close() {
    { std::lock_guard<std::mutex> lock(mutex_); closed_ = true; value_.reset(); }
    cv_.notify_all();
  }
 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<T> value_;
  bool closed_ = false;
};
}
