#include "controller/FlightController.h"

#include <algorithm>
#include <chrono>

#include "dji_error.h"

namespace maicro {
namespace {

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
const Milliseconds kVoiceMotorLimit(8000);

}  // namespace

const char *FlightController::GetBenchPulseState() const {
  switch (benchPulse_.load()) {
    case BenchPulseState::IDLE: return "idle";
    case BenchPulseState::QUEUED: return "queued";
    case BenchPulseState::STARTING: return "starting";
    case BenchPulseState::TIMING: return "timing";
    case BenchPulseState::STOPPING: return "stopping";
    case BenchPulseState::STOPPED: return "stopped_confirmed";
    case BenchPulseState::START_UNKNOWN: return "motor_start_unconfirmed";
    case BenchPulseState::STOP_UNKNOWN: return "motor_stop_unconfirmed";
    case BenchPulseState::AIRBORNE: return "unexpected_airborne";
    case BenchPulseState::REJECTED: return "rejected";
    case BenchPulseState::RC_NOT_P_MODE: return "rc_not_p_mode";
    case BenchPulseState::AUTHORITY_REJECTED: return "authority_rejected";
    case BenchPulseState::RUNNING: return "running";
    case BenchPulseState::TIMEOUT_STOPPED: return "timeout_stopped";
    case BenchPulseState::CANCELLED: return "cancelled";
  }
  return "unknown";
}

bool FlightController::RequestBenchMotorStop() {
  std::lock_guard<std::mutex> lock(voiceMutex_);
  const auto state = benchPulse_.load();
  if (state != BenchPulseState::QUEUED && state != BenchPulseState::STARTING &&
      state != BenchPulseState::TIMING && state != BenchPulseState::RUNNING &&
      state != BenchPulseState::STOPPING)
    return false;
  benchStopRequested_ = true;
  return true;
}

void FlightController::ExecuteBenchMotorPulse(bool voice) {
  benchPulse_ = BenchPulseState::STARTING;
  if (benchStopRequested_) {
    benchPulse_ = BenchPulseState::CANCELLED;
    return;
  }
  VoiceFlightTelemetry state{};
  if (!vehicle_->IsFlightCtrlReady() ||
      !vehicle_->ReadVoiceFlightTelemetry(state) ||
      state.status != MAICRO_FLIGHT_STATUS_STOPED) {
    benchPulse_ = BenchPulseState::REJECTED;
    return;
  }
  const auto authority = vehicle_->StartFlightControl();
  if (authority != 0) {
    benchPulse_ = authority == DJI_ERROR_FC_JOYSTICK_MODULE_RC_NOT_P_MODE
                      ? BenchPulseState::RC_NOT_P_MODE
                      : BenchPulseState::AUTHORITY_REJECTED;
    return;
  }
  auto finish = [this](BenchPulseState result) {
    benchPulse_ = result;
    vehicle_->StopFlightControl();
  };
  if (!vehicle_->ReadVoiceFlightTelemetry(state) ||
      state.status != MAICRO_FLIGHT_STATUS_STOPED ||
      worker_.HasPending()) {
    finish(BenchPulseState::REJECTED);
    return;
  }
  if (benchStopRequested_) {
    finish(BenchPulseState::CANCELLED);
    return;
  }

  // Bound the requested pulse from the start dispatch. An SDK call can
  // return after its deadline. In that case issue the ground stop promptly.
  const auto began = Clock::now();
  const auto stopAt = began + (voice ? kVoiceMotorLimit : Milliseconds(1000));
  const bool startAccepted = vehicle_->FlightControlStartGroundMotors() == 0;
  bool runningObserved = false;
  if (startAccepted) {
    benchPulse_ = voice ? BenchPulseState::RUNNING : BenchPulseState::TIMING;
    while (Clock::now() < stopAt && !benchStopRequested_) {
      if (!vehicle_->ReadVoiceFlightTelemetry(state)) break;
      if (state.status == MAICRO_FLIGHT_STATUS_IN_AIR) {
        finish(BenchPulseState::AIRBORNE);
        return;
      }
      if (state.status == MAICRO_FLIGHT_STATUS_ON_GROUND) runningObserved = true;
      if (runningObserved && state.status == MAICRO_FLIGHT_STATUS_STOPED) break;
      if (voice && !runningObserved && Clock::now() - began >= Milliseconds(1800)) break;
      const auto left = std::chrono::duration_cast<Milliseconds>(stopAt - Clock::now());
      if (left.count() <= 0 ||
          !worker_.SleepMs(static_cast<uint32_t>(std::min(left, Milliseconds(20)).count())))
        break;
    }
  }

  const bool timedOut = voice && Clock::now() >= stopAt && !benchStopRequested_;
  if (vehicle_->ReadVoiceFlightTelemetry(state)) {
    if (state.status == MAICRO_FLIGHT_STATUS_IN_AIR) {
      finish(BenchPulseState::AIRBORNE);
      return;
    }
    runningObserved |= state.status == MAICRO_FLIGHT_STATUS_ON_GROUND;
  }
  benchPulse_ = BenchPulseState::STOPPING;
  if (vehicle_->FlightControlStopGroundMotors() != 0) {
    finish(BenchPulseState::STOP_UNKNOWN);
    return;
  }
  const auto checkUntil = Clock::now() + Milliseconds(1800);
  while (Clock::now() < checkUntil) {
    if (vehicle_->ReadVoiceFlightTelemetry(state)) {
      if (state.status == MAICRO_FLIGHT_STATUS_IN_AIR) {
        finish(BenchPulseState::AIRBORNE);
        return;
      }
      if (state.status == MAICRO_FLIGHT_STATUS_STOPED) {
        finish(!runningObserved ? BenchPulseState::START_UNKNOWN
                                : (timedOut ? BenchPulseState::TIMEOUT_STOPPED : BenchPulseState::STOPPED));
        return;
      }
    }
    if (!worker_.SleepMs(50)) break;
  }
  finish(BenchPulseState::STOP_UNKNOWN);
}

}  // namespace maicro
