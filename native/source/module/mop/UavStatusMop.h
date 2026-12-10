#pragma once

#include <atomic>
#include <mutex>
#include <thread>

#include "dji_mop_channel.h"

namespace maicro {
class UavStatusMop {
 public:
  ~UavStatusMop() { Stop(); }
  bool Start();
  void Stop();

 private:
  void Serve();
  void ReplyToRequests(T_DjiMopChannelHandle client);
  std::atomic<bool> running_{false};
  std::mutex handles_;
  std::thread worker_;
  T_DjiMopChannelHandle listener_ = nullptr;
  T_DjiMopChannelHandle client_ = nullptr;
};
}  // namespace maicro
