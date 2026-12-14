#include "RosFlightBridge.h"
#include "RosBridgeSocket.h"
#include "vision/VisionConsole.h"

#include <cstdio>
#include <cmath>
#include <iomanip>
#include <locale>
#include <poll.h>
#include <sstream>

#include "dji_error.h"
#include "dji_fc_subscription.h"
#include "dji_flight_controller.h"

namespace maicro {
namespace {

const char *FlightState(E_MaicroFlightStatus state) {
  switch (state) {
    case MAICRO_FLIGHT_STATUS_STOPED: return "ground";
    case MAICRO_FLIGHT_STATUS_ON_GROUND: return "motors_on_ground";
    case MAICRO_FLIGHT_STATUS_IN_AIR: return "air";
    default: return "unknown";
  }
}

std::string Rejected(const char *reason) {
  return std::string("{\"queued\":false,\"reason\":\"") + reason + "\"}\n";
}

}  // namespace

RosFlightBridge::RosFlightBridge(FlightController &flight, VehicleBase &vehicle,
                                 bool readOnly, bool allowRootPeer, VisionConsole *vision)
    : flight_(flight), vehicle_(vehicle), readOnly_(readOnly),
      allowRootPeer_(allowRootPeer), vision_(vision) {}

RosFlightBridge::~RosFlightBridge() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
  data_.reset();
}

bool RosFlightBridge::Start(const char *path) {
  if (!path || path[0] != '/') return false;
  path_ = path;
  running_ = true;
  thread_ = std::thread(&RosFlightBridge::Run, this);
  data_ = std::make_unique<RosPsdkData>(readOnly_, allowRootPeer_);
  if (!data_->Start(path_ + ".data")) {
    std::fprintf(stderr, "Could not start the PSDK data socket\n");
    data_.reset();
  }
  return true;
}

void RosFlightBridge::Run() {
  ros_socket::Listener listener(path_);
  while (running_) {
    pollfd event{listener.Refresh(), POLLIN, 0};
    if (poll(&event, 1, 250) <= 0 || !(event.revents & POLLIN)) continue;
    int client = accept4(event.fd, nullptr, nullptr, SOCK_CLOEXEC);
    if (client < 0) continue;
    HandleClient(client);
    close(client);
  }
}

void RosFlightBridge::HandleClient(int client) {
  if (!ros_socket::ConfigureClient(client, allowRootPeer_)) return;
  std::string request;
  while (request.size() < 192 && running_) {
    char byte;
    if (recv(client, &byte, sizeof(byte), 0) != 1) return;
    if (byte == '\n') {
      ros_socket::Write(client, Respond(request));
      return;
    }
    request.push_back(byte);
  }
}

std::string RosFlightBridge::Respond(const std::string &request) {
  if (request.compare(0,7,"VISION_")==0) {
    return vision_ ? vision_->Request(request,readOnly_) : "{\"supported\":false,\"reason\":\"vision_unavailable\"}\n";
  }
  // Keep telemetry, cancellation, status/lookup, priority landing and stop
  // available even when we cannot safely start another controlled maneuver.
  const bool blocked = vehicle_.UplinkBlocked();
  if (blocked && (request == "GO_HOME" || request == "TAKEOFF" ||
                  request == "BENCH_PULSE" || request == "BENCH_START" ||
                  request == "BASIC_TAKEOFF" || request == "SIMULATION_TAKEOFF" ||
                  request.compare(0,21,"BASIC_TAKEOFF_TARGET ") == 0 ||
                  request.compare(0,26,"SIMULATION_TAKEOFF_TARGET ") == 0))
    return Rejected("psdk_uplink_blocked");
  if (request == "BASIC_TAKEOFF") {
    if (readOnly_) return Rejected("read_only");
    const auto id = flight_.PostSimulationTakeoff(false);
    if (!id) return Rejected("flight_controller_busy");
    return "{\"queued\":true,\"request_id\":" + std::to_string(id) + "}\n";
  }
  if(request.compare(0,21,"BASIC_TAKEOFF_TARGET ")==0 || request.compare(0,26,"SIMULATION_TAKEOFF_TARGET ")==0) {
    if(readOnly_)return Rejected("read_only");
    std::istringstream input(request);std::string command,trace,extra;double height=0;
    if(!(input>>command>>trace>>height) || (input>>extra) || trace.size()!=32 ||
       trace.find_first_not_of("0123456789abcdef")!=std::string::npos || !std::isfinite(height) || height<.5 || height>10)
      return Rejected("invalid_takeoff_target");
    const auto id=flight_.PostSimulationTakeoff(command=="SIMULATION_TAKEOFF_TARGET",height,trace);
    if(!id)return Rejected("takeoff_not_ready_or_busy");
    const auto status=flight_.SimulationTakeoffStatus(id);
    return "{\"queued\":true,\"request_id\":"+std::to_string(id)+","+status.substr(1);
  }
  if(request.compare(0,15,"TAKEOFF_LOOKUP ")==0) {
    const auto trace=request.substr(15);
    if(trace.size()!=32 || trace.find_first_not_of("0123456789abcdef")!=std::string::npos)return Rejected("invalid_request");
    return flight_.SimulationTakeoffStatus(0,trace);
  }
  if (request == "SIMULATION_TAKEOFF") {
    if (readOnly_) return Rejected("read_only");
    const auto id = flight_.PostSimulationTakeoff();
    if (!id) return Rejected("flight_controller_busy");
    return "{\"queued\":true,\"request_id\":" + std::to_string(id) + "}\n";
  }
  if (request.compare(0, 26, "SIMULATION_TAKEOFF_STATUS ") == 0) {
    std::istringstream input(request.substr(26));
    uint64_t id;
    std::string extra;
    if (!(input >> id) || (input >> extra)) return Rejected("invalid_request");
    return flight_.SimulationTakeoffStatus(id);
  }
  if (request.compare(0, 6, "MOTION") == 0) {
    if (readOnly_) return "{\"accepted\":false,\"reason\":\"read_only\"}\n";
    return flight_.Motion().Request(flight_, vehicle_, request);
  }
  VoiceFlightTelemetry telemetry{};
  const bool sdkReady = vehicle_.IsFlightCtrlReady();
  const bool fresh = sdkReady && vehicle_.ReadVoiceFlightTelemetry(telemetry);
  if (request == "VEHICLE_STATE") {
    VoiceFlightTelemetry motionState{};
    const char *reason = readOnly_ ? "read_only" : RosMotion::CheckFlight(vehicle_, motionState);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(15) << "{\"sdk_ready\":" << (sdkReady ? "true" : "false")
        << ",\"psdk_uplink_blocked\":" << (blocked ? "true" : "false")
        << ",\"telemetry_ready\":" << (fresh ? "true" : "false")
        << ",\"read_only\":" << (readOnly_ ? "true" : "false")
        << ",\"native_takeoff_active\":" << (flight_.HasActiveTakeoff() ? "true" : "false")
        << ",\"motion_available\":" << (reason ? "false" : "true")
        << ",\"motion_reason\":\"" << (reason ? reason : "ready") << "\""
        << ",\"flight_state\":\"" << (fresh ? FlightState(telemetry.status) : "unknown") << "\""
        << ",\"bench_state\":\"" << flight_.GetBenchPulseState() << "\""
        << ",\"control_loss_count\":" << vehicle_.VoiceControlLossCount();
    if (fresh) {
      if (std::isfinite(telemetry.altitude)) {
        out << ",\"altitude_fused_m\":" << telemetry.altitude;
      }
      float32_t height = 0;
      if (vehicle_.QueryDroneHeightFusion(height) == 0 && std::isfinite(height)) {
        out << ",\"height_fusion_m\":" << height;
      }
      out << ",\"display_mode\":" << static_cast<unsigned>(telemetry.displayMode);
      if (std::isfinite(telemetry.yawDeg)) out << ",\"yaw_deg\":" << telemetry.yawDeg;
      out << ",\"velocity_valid\":" << (telemetry.velocityValid?"true":"false")
          << ",\"velocity_health\":" << static_cast<unsigned>(telemetry.velocityHealth)
          << ",\"velocity_mono_ns\":" << telemetry.velocityMonoNs;
      if(telemetry.velocityValid)out << ",\"velocity_neu_mps\":[" << telemetry.velocityNorth << "," << telemetry.velocityEast << "," << telemetry.velocityUp << "]";
    }
    out << "}\n";
    return out.str();
  }
  if (request == "STATUS") {
    return std::string("{\"sdk_ready\":") + (sdkReady ? "true" : "false") +
        ",\"psdk_uplink_blocked\":" + (blocked ? "true" : "false") +
        ",\"telemetry_ready\":" + (fresh ? "true" : "false") +
        ",\"read_only\":" + (readOnly_ ? "true" : "false") +
        ",\"native_takeoff_active\":" + (flight_.HasActiveTakeoff() ? "true" : "false") +
        ",\"bench_supported\":true,\"bench_voice_supported\":true,\"bench_state\":\"" + flight_.GetBenchPulseState() + "\"" +
        ",\"flight_state\":\"" + (fresh ? FlightState(telemetry.status) : "unknown") + "\"}\n";
  }
  if (request == "PRIORITY_LAND") {
    if (readOnly_) return Rejected("read_only");
    if (!fresh) return Rejected("fresh_telemetry_unavailable");
    flight_.CancelRosFlightMonitor();
    flight_.PostCmd(FlightCmd::LANDING);
    return "{\"queued\":true}\n";
  }
  const bool pulse = request == "BENCH_PULSE";
  const bool benchStart = request == "BENCH_START";
  const bool benchStop = request == "BENCH_STOP";
  const bool goHome = request == "GO_HOME";
  const bool cancelHome = request == "CANCEL_HOME";
  const bool cancelLand = request == "CANCEL_LAND";
  const bool confirmLand = request == "CONFIRM_LAND";
  const bool forceLand = request == "FORCE_LAND";
  if (!pulse && !benchStart && !benchStop && !goHome && !cancelHome &&
      !cancelLand && !confirmLand && !forceLand && request != "TAKEOFF" && request != "LANDING")
    return Rejected("unsupported_action");
  if (readOnly_) return Rejected("read_only");
  if (benchStop) {
    if (fresh && telemetry.status == MAICRO_FLIGHT_STATUS_IN_AIR)
      return Rejected("flight_state_mismatch");
    if (!flight_.RequestBenchMotorStop()) return Rejected("no_active_bench");
    return "{\"queued\":true}\n";
  }
  if (!fresh) return Rejected("fresh_telemetry_unavailable");

  if (cancelHome || cancelLand || confirmLand || forceLand) {
    if (telemetry.status != MAICRO_FLIGHT_STATUS_IN_AIR) return Rejected("flight_state_mismatch");
    const bool landing = telemetry.displayMode == DJI_FC_SUBSCRIPTION_DISPLAY_MODE_AUTO_LANDING;
    const bool homing = telemetry.displayMode == DJI_FC_SUBSCRIPTION_DISPLAY_MODE_NAVI_GO_HOME;
    if ((cancelHome && !homing) || (!cancelHome && !landing)) return Rejected("display_mode_mismatch");
    const auto rc = cancelHome ? DjiFlightController_CancelGoHome()
        : cancelLand ? DjiFlightController_CancelLanding()
        : confirmLand ? DjiFlightController_StartConfirmLanding() : DjiFlightController_StartForceLanding();
    if (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS && (cancelHome || cancelLand)) {
      flight_.CancelRosFlightMonitor();
    }
    std::ostringstream out;
    out << "{\"queued\":" << (rc == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS ? "true" : "false")
        << ",\"reason\":\"sdk_code=0x" << std::hex << rc << "\"}\n";
    return out.str();
  }
  const bool takeoff = request == "TAKEOFF";
  const auto required = request == "LANDING" || goHome
      ? MAICRO_FLIGHT_STATUS_IN_AIR : MAICRO_FLIGHT_STATUS_STOPED;
  if (telemetry.status != required) return Rejected("flight_state_mismatch");
  auto cmd = takeoff ? FlightCmd::TAKEOFF : FlightCmd::LANDING;
  if (pulse) cmd = FlightCmd::BENCH_MOTOR_PULSE;
  if (benchStart) cmd = FlightCmd::BENCH_MOTOR_START;
  if (goHome) cmd = FlightCmd::ROS_GO_HOME;
  if (!flight_.PostRosCommand(cmd))
    return Rejected("flight_controller_busy");
  return "{\"queued\":true}\n";
}

}  // namespace maicro
