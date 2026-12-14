#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace maicro {
// There is no command queue here. Only the read-only FC probe runs while
// blocked. A stale probe cannot clear a subsequent timeout.
class UplinkGuard {
 public:
  using Duration = std::chrono::milliseconds;
  explicit UplinkGuard(Duration delay = Duration(5000)) : delay_(delay) {}
  ~UplinkGuard() { Stop(); }
  bool Blocked() const { return blocked_.load(); }
  // A parameter read may recover before the authority endpoint does.
  // Only a real authority ACK resets the backoff for successive E1s.
  void AuthorityConfirmed() {
    std::lock_guard<std::mutex> lock(mutex_);
    nextDelay_ = delay_;
  }
  void Trip() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!Blocked()) {
      currentDelay_ = nextDelay_;
      nextDelay_ = std::min(nextDelay_ * 2, Duration(60000));
    }
    blocked_ = true;
    ++generation_;
    cv_.notify_one();
  }
  void Start(std::function<bool()> probe) {
    worker_ = std::thread([this, probe] {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!stopping_) {
        cv_.wait(lock, [this]{ return stopping_ || Blocked(); });
        const auto generation = generation_;
        auto delay = currentDelay_;
        while (!stopping_ && generation_ == generation && Blocked()) {
          if (cv_.wait_for(lock, delay, [&]{ return stopping_ || generation_ != generation; })) break;
          lock.unlock();
          const bool healthy = probe();
          lock.lock();
          if (healthy && generation_ == generation && !stopping_) blocked_ = false;
          delay = std::min(delay * 2, Duration(60000));
        }
      }
    });
  }
  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
      cv_.notify_one();
    }
    if (worker_.joinable()) worker_.join();
  }

 private:
  const Duration delay_;
  Duration currentDelay_{delay_}, nextDelay_{delay_};
  std::atomic<bool> blocked_{false};
  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  bool stopping_ = false;
  unsigned generation_ = 0;
};
}  // namespace maicro
