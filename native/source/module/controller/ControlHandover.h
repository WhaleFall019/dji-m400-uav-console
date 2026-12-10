#pragma once
#include <chrono>
#include <thread>
#include "vehicle/VehicleBase.h"
#include "TaskWorker.h"
#include "MaicroLogger.inl"

namespace maicro {
// Normal cancellation is NOT SDK emergency braking. Never obtain authority here:
// an RC/MSDK takeover must never be overwritten by a late STOP or cleanup.
// Success means our controller has stopped and an external owner was observed;
// it does not certify that the aircraft is motionless or that obstacles are absent.
inline const char *WaitForTrackControl(VehicleBase *v,TaskWorker *worker) {
  for(int i=0;i<40;++i) {
    if(worker->HasPending())return "interrupted";
    const auto owner=v->ControlOwnerSnapshot();
    if(owner==FlightControlOwner::PSDK)return nullptr;
    if(owner==FlightControlOwner::INTERNAL)return "authority";
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return "control_acquire_unconfirmed";
}
inline const char *StopAndReleaseControl(VehicleBase *v, TaskWorker *worker=nullptr) {
  if (!v || !v->IsFlightCtrlReady()) return "flightctrl";
  using Owner=FlightControlOwner;
  const auto external=[](Owner o){return o==Owner::RC || o==Owner::MSDK;};
  auto owner=v->ControlOwnerSnapshot();
  MAICRO_WARN("CONTROL_HANDOVER_SAFE_V1 begin owner=%d loss=%u",(int)owner,v->ControlLossCount());
  if (external(owner)) return nullptr;
  if (owner==Owner::INTERNAL) return "control_internal";
  const auto loss=v->ControlLossCount();
  if (owner==Owner::PSDK) {
    // Zero is safe only in velocity mode, not altitude/position joystick modes.
    const auto mode=v->SetVelocityControlGround();
    MAICRO_INFO("CONTROL_HANDOVER_SAFE_V1 velocity_mode rc=%lld",(long long)mode);
    if (!mode) for (int i=0;i<4;++i) {
      owner=v->ControlOwnerSnapshot();
      if (external(owner)) return nullptr;
      if (owner!=Owner::PSDK || v->ControlLossCount()!=loss) break;
      const auto rc=v->FeedVelocity(VelocityVector{},ScriptVelocityLimits());
      MAICRO_INFO("CONTROL_HANDOVER_SAFE_V1 zero rc=%lld owner=%d",(long long)rc,(int)owner);
      if (rc) break; // Still release authority; do not hide an SDK rejection.
      if (worker) {if (!worker->SleepMs(50)) break;}
      else std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  owner=v->ControlOwnerSnapshot();
  if (external(owner)) return nullptr;
  if (owner==Owner::INTERNAL || v->ControlLossCount()!=loss) return "control_release_unconfirmed";
  // UNKNOWN: release is allowed, but no zero-velocity packets were sent and
  // no success is reported without observing a subsequent external owner.
  const auto rc=v->StopFlightControl();
  MAICRO_INFO("CONTROL_HANDOVER_SAFE_V1 release rc=%lld owner=%d",(long long)rc,(int)v->ControlOwnerSnapshot());
  for (int i=0;i<40;++i) {
    owner=v->ControlOwnerSnapshot();
    if (external(owner)) return nullptr;
    if (rc || owner==Owner::INTERNAL) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  MAICRO_ERROR("CONTROL_HANDOVER_SAFE_V1 UNCONFIRMED owner=%d release_rc=%lld",(int)owner,(long long)rc);
  return rc ? "control_release_failed" : "control_release_unconfirmed";
}
} // namespace maicro
