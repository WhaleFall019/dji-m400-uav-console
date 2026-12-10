#pragma once

#include <chrono>
#include <mutex>
#include <string>

namespace maicro {
class FlightController;
class TaskWorker;
class VehicleBase;
struct VoiceFlightTelemetry;

// Run maneuvers on the same worker as Pilot, MOP and the existing ROS services.
class RosMotion {
public:
  static const char *CheckFlight(VehicleBase &vehicle, VoiceFlightTelemetry &telemetry);
  std::string Request(FlightController &flight, VehicleBase &vehicle, const std::string &line);
  void Run(VehicleBase &vehicle, TaskWorker &worker);

private:
  enum class Phase { QUEUED, RUNNING, SUCCEEDED, CANCELED, ABORTED };
  using Clock = std::chrono::steady_clock;
  struct RequestData {
    std::string id;
    std::string kind;
    double x = 0, y = 0, z = 0;
    Clock::time_point lease{};
    Phase phase = Phase::ABORTED;
    const char *reason = "no_goal";
    bool cancel = false;
  };

  bool Active() const;
  void ExpireQueued(Clock::time_point now);
  std::string Reply() const;

  std::mutex mutex_;
  RequestData goal_;
};
}  // namespace maicro
