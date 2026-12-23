#pragma once
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <utility>
namespace rm_search {
// One unread compressed frame. Replacing a frame never queues old work.
template<class T> class LatestFrame {
 public:
  void put(std::shared_ptr<T> frame) {
    {std::lock_guard<std::mutex> lock(mutex_); frame_ = std::move(frame);}
    changed_.notify_one();
  }
  std::shared_ptr<T> take(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock, timeout, [this] {return bool(frame_);});
    return std::exchange(frame_, nullptr);
  }
  void clear() {std::lock_guard<std::mutex> lock(mutex_); frame_.reset();}
 private:
  std::mutex mutex_;
  std::condition_variable changed_;
  std::shared_ptr<T> frame_;
};
}
