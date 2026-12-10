#include "controller/FlightController.h"

namespace maicro {
const char *FlightController::RequestVisualFollow(uint64_t epoch,uint64_t id,const FollowSettings &settings) {
  std::lock_guard<std::mutex> lock(voiceMutex_);
  if (!vehicle_ || !vehicle_->IsFlightCtrlReady()) return "flightctrl";
  if (followBusy_) return "busy";
  if (const char *error=follow_.Reserve(epoch,id,settings)) return error;
  const auto token=voiceGeneration_+1;
  if (!worker_.PostIfIdle(static_cast<int>(FlightCmd::VISUAL_FOLLOW),token)) {
    follow_.Cancel(); return "busy";
  }
  voiceGeneration_=token; followBusy_=true;
  return nullptr;
}
const char *FlightController::RequestVisualRecon(const ReconRequest &request,const FollowSettings &settings) {
  std::lock_guard<std::mutex> lock(voiceMutex_);
  if (!vehicle_ || !vehicle_->IsFlightCtrlReady()) return "flightctrl";
  if (followBusy_) return "busy";
  auto selected=request;
  selected.fpv=!vehicle_->IsGimbalAvailable();
  if (const char *error=follow_.ReserveRecon(selected,settings)) return error;
  const auto token=voiceGeneration_+1;
  if (!worker_.PostIfIdle(static_cast<int>(FlightCmd::VISUAL_FOLLOW),token)) {
    follow_.Cancel(); return "busy";
  }
  voiceGeneration_=token; followBusy_=true;
  return nullptr;
}
bool FlightController::RequestVisualFollowStop() {
  std::lock_guard<std::mutex> lock(voiceMutex_);
  // Cancellation cannot replace a queued landing or re-acquire authority.
  follow_.Cancel();
  return true;
}
}
