#pragma once
#include "controller/TaskWorker.h"
#include "vehicle/VehicleBase.h"

namespace maicro {
// Following and reconnaissance share the existing UAV flight worker. The
// interface deliberately excludes takeoff, landing and route scheduling.
class VisualFlightContext {
 public:
  virtual ~VisualFlightContext() = default;
  virtual TaskWorker &Worker() = 0;
  virtual VehicleBase *Vehicle() = 0;
};
}
