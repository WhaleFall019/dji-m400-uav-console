#pragma once

#include <chrono>
#include <mutex>
#include <string>
#include <cmath>
#include <cstdint>
#include <vector>
#include "mop/MotionControl.h"
#include "vehicle/VehicleTypes.h"

namespace maicro {
inline VelocityVector FixedMotionVelocity(double north,double east,double up) {
  VelocityVector out;
  const double horizontal=std::hypot(north,east);
  if (horizontal>0.35) {out.x=north/horizontal*2.0;out.y=east/horizontal*2.0;}
  out.z=std::abs(up)>0.25?std::copysign(1.0,up):0;
  return out;
}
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
    bool measured = false;
    double altitude = 0, targetAltitude = 0, horizontalError = 0, verticalError = 0;
    int64_t queuedNs=0,workerNs=0,authorityNs=0,firstCommandNs=0,firstMotionNs=0;
    bool motionObservationAvailable=false;
    bool absoluteAltitude=false;
    double requestedAltitude=0;
    std::vector<MotionVector> path;
    size_t waypointIndex=0;
    int64_t waypointNs=0;
  };

  bool Active() const;
  void ExpireQueued(Clock::time_point now);
  std::string Reply() const;

  std::mutex mutex_;
  RequestData goal_;
  struct PreparedPath {std::string id;std::vector<MotionVector> legs;Clock::time_point deadline{};};
  PreparedPath prepared_;
  struct PreparedAltitude {std::string id;double altitude=0,delta=0;Clock::time_point deadline{};};
  PreparedAltitude preparedAltitude_;
};
}  // namespace maicro
