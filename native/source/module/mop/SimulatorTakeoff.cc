#include "controller/FlightController.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <regex>
#include <sstream>
#include <iomanip>

namespace maicro {
namespace {

// The status bridge on the Mac emits this fixed JSON schema. It is read-only
// and is forwarded to this loopback port by the existing SSH connection.
bool SimulatorOnGround() {
  const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) return false;
  struct CloseSocket {
    int fd;
    ~CloseSocket() { close(fd); }
  } socketOwner{fd};
  timeval timeout{0, 250000};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(18106);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) return false;
  const std::string request = "GET /state HTTP/1.1\r\nHost: 127.0.0.1:18106\r\nConnection: close\r\n\r\n";
  if (send(fd, request.data(), request.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(request.size())) return false;
  std::string response;
  char buffer[1024];
  ssize_t received;
  while ((received = recv(fd, buffer, sizeof(buffer), 0)) > 0) {
    response.append(buffer, received);
    if (response.size() > 4096) return false;
  }
  if (received < 0 || response.compare(0, 12, "HTTP/1.1 200") != 0) return false;
  const auto header = response.find("\r\n\r\n");
  if (header == std::string::npos) return false;
  const auto body = response.substr(header + 4);
  if (body.find("\"ready\":true") == std::string::npos ||
      body.find("\"aircraft\":\"pm440\"") == std::string::npos ||
      body.find("\"flying\":false") == std::string::npos ||
      body.find("\"motors_running\":false") == std::string::npos) return false;
  static const std::regex agePattern("\\\"age_ms\\\":([0-9]{1,3})[,}]");
  std::smatch age;
  return std::regex_search(body, age, agePattern) && std::stoi(age[1]) < 500;
}

}  // namespace

uint64_t FlightController::PostSimulationTakeoff(bool simulated,double targetHeightM,const std::string &traceId) {
  std::lock_guard<std::mutex> voiceLock(voiceMutex_);
  const auto stage = voiceStatus_.stage;
  if (stage != VoiceFlightStage::IDLE && stage != VoiceFlightStage::COMPLETE &&
      stage != VoiceFlightStage::FAILED) return 0;
  std::lock_guard<std::mutex> stateLock(simulationMutex_);
  if(!traceId.empty() && traceId==simulationTraceId_)return simulationGeneration_;
  VoiceFlightTelemetry origin{};
  if(targetHeightM!=0 && (!std::isfinite(targetHeightM) || targetHeightM<.5 || targetHeightM>10 ||
      !vehicle_->IsFlightCtrlReady() || !vehicle_->ReadVoiceFlightTelemetry(origin) ||
      origin.status!=MAICRO_FLIGHT_STATUS_STOPED || !std::isfinite(origin.altitude)))return 0;
  const auto token = voiceGeneration_ + 1;
  if (!worker_.PostIfIdle(static_cast<int>(simulated ? FlightCmd::SIMULATION_TAKEOFF : FlightCmd::BASIC_TAKEOFF), token)) return 0;
  voiceGeneration_ = token;
  ++simulationGeneration_;
  simulationTargetHeightM_=targetHeightM;simulationOriginAltitude_=origin.altitude;simulationTraceId_=traceId;
  simulationHeightLimitFailed_=false;
  simulationPhase_ = "queued";
  simulationCode_ = 0;
  simulationReason_ = "queued";
  simulationQueuedNs_=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  simulationWorkerNs_=simulationAuthorityNs_=simulationCommandNs_=simulationAirborneNs_=simulationAutoFinishedNs_=simulationFinishedNs_=0;
  return simulationGeneration_;
}

std::string FlightController::SimulationTakeoffStatus(uint64_t generation,const std::string &traceId) {
  std::lock_guard<std::mutex> lock(simulationMutex_);
  if ((traceId.empty() && generation != simulationGeneration_) ||
      (!traceId.empty() && traceId!=simulationTraceId_))return "{\"phase\":\"failed\",\"reason\":\"unknown_request\"}\n";
  std::ostringstream out;
  out << "{\"phase\":\"" << simulationPhase_ << "\",\"reason\":\"" << simulationReason_
      << "\",\"sdk_code\":\"0x" << std::hex << simulationCode_ << "\"" << std::dec
      << ",\"queued_mono_ns\":" << simulationQueuedNs_ << ",\"worker_mono_ns\":" << simulationWorkerNs_
      << ",\"authority_mono_ns\":" << simulationAuthorityNs_ << ",\"first_command_mono_ns\":" << simulationCommandNs_
      << ",\"first_motion_mono_ns\":" << simulationAirborneNs_ << ",\"auto_finished_mono_ns\":" << simulationAutoFinishedNs_ << ",\"completed_mono_ns\":" << simulationFinishedNs_;
  if(simulationTargetHeightM_>0)out<<std::setprecision(15)<<",\"target_height_m\":"<<simulationTargetHeightM_
      <<",\"origin_altitude_fused_m\":"<<simulationOriginAltitude_
      <<",\"target_altitude_fused_m\":"<<simulationOriginAltitude_+simulationTargetHeightM_;
  if(!traceId.empty())out<<",\"queued\":true,\"request_id\":"<<simulationGeneration_;
  out<<"}\n";
  return out.str();
}

bool FlightController::HasActiveTakeoff() {
  std::lock_guard<std::mutex> lock(simulationMutex_);
  return simulationPhase_=="queued" || simulationPhase_=="running";
}

void FlightController::ExecuteSimulationTakeoff(bool simulated) {
  double targetHeight=0,originAltitude=0;std::string traceId;
  auto finish = [this](bool success, uint64_t code, const char *reason) {
    std::lock_guard<std::mutex> lock(simulationMutex_);
    simulationPhase_ = success ? "succeeded" : "failed";
    simulationCode_ = code;
    simulationReason_ = reason;
    simulationFinishedNs_=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  };
  {
    std::lock_guard<std::mutex> lock(simulationMutex_);
    simulationPhase_ = "running";
    simulationWorkerNs_=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    targetHeight=simulationTargetHeightM_;originAltitude=simulationOriginAltitude_;traceId=simulationTraceId_;
  }
  VoiceFlightTelemetry state{};
  if ((simulated && !SimulatorOnGround()) || !vehicle_->ReadVoiceFlightTelemetry(state) ||
      state.status != MAICRO_FLIGHT_STATUS_STOPED) {
    finish(false, 0, "simulator_not_ready_on_ground");
    return;
  }
  // The standard takeoff path includes a fixed additional climb to 3 m.
  // The simulator client applies its requested target height after auto-takeoff.
  bool obtained = false;
  bool success = DoTakeoff(&obtained, false,originAltitude+targetHeight,targetHeight>0,originAltitude,traceId);
  uint64_t code = vehicle_->LastFlightControlError();
  if (!success && obtained) vehicle_->StopFlightControl();
  bool limitFailed=false;
  {std::lock_guard<std::mutex> lock(simulationMutex_);limitFailed=simulationHeightLimitFailed_;}
  finish(success, code, success ? "takeoff_complete" : limitFailed ? "height_limit_unconfirmed" : "takeoff_rejected");
}

void FlightController::RecordTakeoffTiming(const char *stage) {
  const auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  std::lock_guard<std::mutex> lock(simulationMutex_);
  const std::string name(stage);
  if(name=="authority")simulationAuthorityNs_=now;
  else if(name=="command")simulationCommandNs_=now;
  else if(name=="airborne")simulationAirborneNs_=now;
  else if(name=="auto_finished")simulationAutoFinishedNs_=now;
}

}  // namespace maicro
