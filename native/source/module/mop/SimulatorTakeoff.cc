#include "controller/FlightController.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <regex>
#include <sstream>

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

uint64_t FlightController::PostSimulationTakeoff(bool simulated) {
  std::lock_guard<std::mutex> voiceLock(voiceMutex_);
  const auto stage = voiceStatus_.stage;
  if (stage != VoiceFlightStage::IDLE && stage != VoiceFlightStage::COMPLETE &&
      stage != VoiceFlightStage::FAILED) return 0;
  std::lock_guard<std::mutex> stateLock(simulationMutex_);
  const auto token = voiceGeneration_ + 1;
  if (!worker_.PostIfIdle(static_cast<int>(simulated ? FlightCmd::SIMULATION_TAKEOFF : FlightCmd::BASIC_TAKEOFF), token)) return 0;
  voiceGeneration_ = token;
  ++simulationGeneration_;
  simulationPhase_ = "queued";
  simulationCode_ = 0;
  simulationReason_ = "queued";
  return simulationGeneration_;
}

std::string FlightController::SimulationTakeoffStatus(uint64_t generation) {
  std::lock_guard<std::mutex> lock(simulationMutex_);
  if (generation != simulationGeneration_) return "{\"phase\":\"failed\",\"reason\":\"unknown_request\"}\n";
  std::ostringstream out;
  out << "{\"phase\":\"" << simulationPhase_ << "\",\"reason\":\"" << simulationReason_
      << "\",\"sdk_code\":\"0x" << std::hex << simulationCode_ << "\"}\n";
  return out.str();
}

void FlightController::ExecuteSimulationTakeoff(bool simulated) {
  auto finish = [this](bool success, uint64_t code, const char *reason) {
    std::lock_guard<std::mutex> lock(simulationMutex_);
    simulationPhase_ = success ? "succeeded" : "failed";
    simulationCode_ = code;
    simulationReason_ = reason;
  };
  {
    std::lock_guard<std::mutex> lock(simulationMutex_);
    simulationPhase_ = "running";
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
  bool success = DoTakeoff(&obtained, false);
  uint64_t code = vehicle_->LastFlightControlError();
  if (!success && obtained) vehicle_->StopFlightControl();
  finish(success, code, success ? "takeoff_complete" : "takeoff_rejected");
}

}  // namespace maicro
