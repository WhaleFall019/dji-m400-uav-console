#pragma once
#include <atomic>
#include <mutex>
#include <string>
#include "vision/VisionFollowBridge.h"

namespace maicro {
class VisionConsole {
 public:
  VisionConsole(FlightController &flight, E_MaicroMountPosition camera);
  ~VisionConsole();
  void Stop();
  std::string Request(const std::string &request,bool readOnly);
 private:
  std::string Status();
  FlightController &flight_;
  VisionService vision_;
  VisionFollowBridge bridge_;
  std::mutex eventMutex_;
  std::string phase_="IDLE";
  std::atomic<bool> stopped_{false};
  std::atomic<bool> simulationMission_{false};
};
}
