#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace m400 {
using Clock = std::chrono::steady_clock;
constexpr int kSdkOwner = 4;
constexpr uint8_t kGround = 0, kInAir = 2, kUnknown = 255;
constexpr uint8_t kGpsMode = 6, kSdkMode = 17, kLandingMode = 12, kTakeoffMode = 11;
constexpr uint16_t kM400 = 103;

struct Status {
  uint16_t aircraft_type = 0;
  std::string firmware;
  bool connected = false;
  bool fresh = false;
  uint8_t flight = kUnknown;
  uint8_t display = kUnknown;
  uint8_t gps = kUnknown;
  int16_t owner = -1;
  int16_t owner_event = -1;
  uint64_t event_sequence = 0;
  uint64_t flight_sequence = 0;
};

struct Setpoint {
  double x = 0;
  double y = 0;
  double z = 0;
  double yaw = 0;
  bool absolute_yaw = false;
};

class Backend {
 public:
  virtual ~Backend() = default;
  virtual Status status() = 0;
  virtual uint64_t obtain() = 0;
  virtual uint64_t release() = 0;
  virtual uint64_t startFlight(bool takeoff) = 0;
  virtual uint64_t cancelLanding() = 0;
  virtual uint64_t send(Setpoint command) = 0;
};

std::unique_ptr<Backend> makeBackend(const std::string &kind, const std::string &previous_socket);
#ifdef M400_HAS_PSDK
std::unique_ptr<Backend> makePsdkBackend(const std::string &previous_socket);
#endif
}
