#include "backend.hpp"

#include <stdexcept>
#include <utility>

namespace m400 {
namespace {
constexpr uint64_t kUnavailable = 0xFFFFFFFFFFFFFFFFULL;

class Disabled : public Backend {
 public:
  Status status() override { return {}; }
  uint64_t obtain() override { return kUnavailable; }
  uint64_t release() override { return kUnavailable; }
  uint64_t startFlight(bool) override { return kUnavailable; }
  uint64_t cancelLanding() override { return kUnavailable; }
  uint64_t send(Setpoint) override { return kUnavailable; }
};

class Simulated : public Backend {
 public:
  Status status() override {
    ++state_.flight_sequence;
    if (state_.display == kTakeoffMode || state_.display == kLandingMode) {
      if (Clock::now() >= transition_end_) {
        state_.flight = state_.display == kTakeoffMode ? kInAir : kGround;
        state_.display = kGpsMode;
      }
    }
    return state_;
  }
  uint64_t obtain() override {
    state_.owner = kSdkOwner;
    state_.owner_event = 3;
    ++state_.event_sequence;
    return 0;
  }
  uint64_t release() override {
    state_.owner = 0;
    state_.owner_event = 0;
    ++state_.event_sequence;
    return 0;
  }
  uint64_t startFlight(bool takeoff) override {
    if (state_.owner != kSdkOwner) return kUnavailable;
    state_.display = takeoff ? kTakeoffMode : kLandingMode;
    transition_end_ = Clock::now() + std::chrono::seconds(1);
    return 0;
  }
  uint64_t cancelLanding() override {
    if (state_.display != kLandingMode) return kUnavailable;
    state_.display = kGpsMode;
    return 0;
  }
  uint64_t send(Setpoint) override { return state_.owner == kSdkOwner ? 0 : kUnavailable; }
 private:
  Status state_{kM400, "", true, true, kGround, kGpsMode, 5, 0, -1, 0, 0};
  Clock::time_point transition_end_;
};
}

std::unique_ptr<Backend> makeBackend(const std::string &kind, const std::string &previous_socket) {
  if (kind == "disabled") return std::make_unique<Disabled>();
  if (kind == "sim") return std::make_unique<Simulated>();
#ifdef M400_HAS_PSDK
  if (kind == "psdk") return makePsdkBackend(previous_socket);
#else
  (void)previous_socket;
#endif
  throw std::runtime_error("未构建或不支持的后端：" + kind);
}
}
