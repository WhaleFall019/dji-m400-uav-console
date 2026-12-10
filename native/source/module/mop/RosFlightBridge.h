#pragma once

#include <atomic>
#include <string>
#include <thread>

#include "controller/FlightController.h"
#include "mop/RosPsdkData.h"
#include "vehicle/VehicleBase.h"

namespace maicro {
class VisionConsole;

class RosFlightBridge {
 public:
  RosFlightBridge(FlightController &flight, VehicleBase &vehicle, bool readOnly,
                  bool allowRootPeer = false, VisionConsole *vision = nullptr);
  ~RosFlightBridge();

  bool Start(const char *path);

 private:
  void Run();
  void HandleClient(int client);
  std::string Respond(const std::string &request);

  FlightController &flight_;
  VehicleBase &vehicle_;
  bool readOnly_;
  bool allowRootPeer_;
  VisionConsole *vision_;
  std::string path_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  std::unique_ptr<RosPsdkData> data_;
};

}  // namespace maicro
