#include "mop/RosMotion.h"

#include <algorithm>
#include <cmath>
#include <locale>
#include <sstream>
#include <iomanip>

#include "controller/FlightController.h"
#include "controller/TaskWorker.h"
#include "dji_error.h"
#include "dji_fc_subscription.h"
#include "vehicle/VehicleBase.h"

namespace maicro {
namespace {
constexpr double kPi = 3.141592653589793;
constexpr double kRadiansPerDegree = kPi / 180.0;
constexpr double kEarthRadius = 6378137.0;
constexpr auto kLease = std::chrono::seconds(2);

std::string Rejected(const char *reason) {
  return std::string("{\"accepted\":false,\"reason\":\"") + reason + "\"}\n";
}

double Limit(double value, double maximum) {
  return std::max(-maximum, std::min(maximum, value));
}

bool ValidId(const std::string &id) {
  return id.size() == 32 && id.find_first_not_of("0123456789abcdef") == std::string::npos;
}
}  // namespace

const char *RosMotion::CheckFlight(VehicleBase &vehicle, VoiceFlightTelemetry &state) {
  if (!vehicle.IsFlightCtrlReady() || !vehicle.ReadVoiceFlightTelemetry(state))
    return "fresh_telemetry_unavailable";
  if (state.status != MAICRO_FLIGHT_STATUS_IN_AIR) return "flight_state_mismatch";
  if (!std::isfinite(state.altitude)) return "fused_altitude_unavailable";
  if (state.displayMode != DJI_FC_SUBSCRIPTION_DISPLAY_MODE_P_GPS &&
      state.displayMode != DJI_FC_SUBSCRIPTION_DISPLAY_MODE_NAVI_SDK_CTRL)
    return "display_mode_mismatch";
  T_DjiFcSubscriptionGpsDetails gps{};
  T_DjiDataTimestamp timestamp{};
  const auto rc = DjiFcSubscription_GetLatestValueOfTopic(
      DJI_FC_SUBSCRIPTION_TOPIC_GPS_DETAILS, reinterpret_cast<uint8_t *>(&gps), sizeof(gps), &timestamp);
  if (rc != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS ||
      (gps.fixState != DJI_FC_SUBSCRIPTION_GPS_FIX_STATE_3D_FIX &&
       gps.fixState != DJI_FC_SUBSCRIPTION_GPS_FIX_STATE_GPS_PLUS_DEAD_RECKONING) ||
      state.position.satelliteNum < 4 || !std::isfinite(state.position.latitude) ||
      !std::isfinite(state.position.longitude) || !std::isfinite(state.position.altitude) ||
      !std::isfinite(state.yawDeg) || std::abs(state.position.latitude) >= 85 ||
      std::abs(state.position.longitude) > 180)
    return "position_unavailable";
  return nullptr;
}

bool RosMotion::Active() const {
  return goal_.phase == Phase::QUEUED || goal_.phase == Phase::RUNNING;
}

void RosMotion::ExpireQueued(Clock::time_point now) {
  if (goal_.phase == Phase::QUEUED && now >= goal_.lease) {
    goal_.phase = Phase::ABORTED;
    goal_.reason = "worker_not_started";
  }
}

std::string RosMotion::Reply() const {
  const char *phase = "aborted";
  switch (goal_.phase) {
    case Phase::QUEUED: phase = "queued"; break;
    case Phase::RUNNING: phase = "running"; break;
    case Phase::SUCCEEDED: phase = "succeeded"; break;
    case Phase::CANCELED: phase = "canceled"; break;
    case Phase::ABORTED: break;
  }
  std::ostringstream out;
  out.imbue(std::locale::classic());out << std::setprecision(8);
  out << "{\"accepted\":true,\"phase\":\"" << phase << "\",\"reason\":\"" << goal_.reason << "\"";
  if (goal_.measured) out << ",\"altitude_source\":\"altitude_fused\",\"altitude_fused_m\":" << goal_.altitude
      << ",\"target_altitude_fused_m\":" << goal_.targetAltitude
      << ",\"horizontal_error_m\":" << goal_.horizontalError << ",\"vertical_error_m\":" << goal_.verticalError;
  out << "}\n";return out.str();
}

std::string RosMotion::Request(FlightController &flight, VehicleBase &vehicle, const std::string &line) {
  std::istringstream args(line);
  args.imbue(std::locale::classic());
  std::string cmd, id, extra;
  if (!(args >> cmd >> id) || !ValidId(id)) return Rejected("invalid_goal_id");
  const auto now = Clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  ExpireQueued(now);
  if (cmd == "MOTION_STATUS" || cmd == "MOTION_CANCEL") {
    if (args >> extra) return Rejected("invalid_request");
    if (id != goal_.id) return Rejected("unknown_goal");
    if (cmd == "MOTION_STATUS" && goal_.phase == Phase::RUNNING && now < goal_.lease)
      goal_.lease = now + kLease;
    if (cmd == "MOTION_CANCEL" && Active()) {
      goal_.cancel = true;
      if (goal_.phase == Phase::QUEUED) {
        goal_.phase = Phase::CANCELED;
        goal_.reason = "client_cancel";
      }
    }
    return Reply();
  }
  RequestData candidate;
  if (cmd != "MOTION" || !(args >> candidate.kind >> candidate.x >> candidate.y >> candidate.z) ||
      (args >> extra) || !std::isfinite(candidate.x) || !std::isfinite(candidate.y) ||
      !std::isfinite(candidate.z)) return Rejected("invalid_request");
  const bool hover = candidate.kind == "hover" && candidate.x >= 0.5 && candidate.x <= 30 &&
      candidate.y == 0 && candidate.z == 0;
  const bool rotate = candidate.kind == "rotate" && std::abs(candidate.x) >= 0.035 &&
      std::abs(candidate.x) <= kPi && candidate.y == 0 && candidate.z == 0;
  const bool move = candidate.kind == "move" && std::hypot(candidate.x, candidate.y) <= 10 &&
      std::abs(candidate.z) <= 3 && std::hypot(std::hypot(candidate.x, candidate.y), candidate.z) >= 0.5;
  if (!hover && !rotate && !move) return Rejected("invalid_goal");
  if (id == goal_.id) return Reply();
  if (Active()) return Rejected("flight_controller_busy");
  VoiceFlightTelemetry state{};
  if (const char *reason = CheckFlight(vehicle, state)) return Rejected(reason);
  if (!flight.PostRosCommand(FlightCmd::ROS_MOTION)) return Rejected("flight_controller_busy");
  candidate.id = id;
  candidate.phase = Phase::QUEUED;
  candidate.reason = "queued";
  candidate.lease = now + kLease;
  goal_ = std::move(candidate);
  return Reply();
}

void RosMotion::Run(VehicleBase &vehicle, TaskWorker &worker) {
  RequestData request;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ExpireQueued(Clock::now());
    if (goal_.phase != Phase::QUEUED) return;
    goal_.phase = Phase::RUNNING;
    goal_.reason = "obtaining_authority";
    request = goal_;
  }
  auto finish = [&](Phase phase, const char *reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_.phase = phase;
    goal_.reason = reason;
    MAICRO_INFO("ROS_MOTION_RESULT id=%s kind=%s reason=%s h_error=%.3f z_error=%.3f altitude=%.3f target=%.3f source=altitude_fused",
                goal_.id.c_str(),goal_.kind.c_str(),reason,goal_.horizontalError,goal_.verticalError,goal_.altitude,goal_.targetAltitude);
  };
  VoiceFlightTelemetry initial{};
  if (const char *reason = CheckFlight(vehicle, initial)) {
    finish(Phase::ABORTED, reason);
    return;
  }
  const auto authorityCount = vehicle.VoiceControlLossCount();
  if (worker.HasPending() || vehicle.StartFlightControl()) {
    finish(Phase::ABORTED, "authority_unavailable");
    return;
  }
  const auto begin = Clock::now();
  const bool horizontalRequested=std::hypot(request.x,request.y)>1e-6;
  const bool verticalRequested=std::abs(request.z)>1e-6;
  const double targetAltitude=initial.altitude+request.z;
  auto lastProgress=begin;
  MAICRO_INFO("ROS_MOTION_START id=%s kind=%s x=%.3f y=%.3f z=%.3f altitude=%.3f target=%.3f source=altitude_fused",
              request.id.c_str(),request.kind.c_str(),request.x,request.y,request.z,initial.altitude,targetAltitude);
  const auto targetNorth = request.x * std::cos(initial.yawDeg * kRadiansPerDegree) +
      request.y * std::sin(initial.yawDeg * kRadiansPerDegree);
  const auto targetEast = request.x * std::sin(initial.yawDeg * kRadiansPerDegree) -
      request.y * std::cos(initial.yawDeg * kRadiansPerDegree);
  double previousYaw = initial.yawDeg, turnedDeg = 0;
  Phase phase = Phase::ABORTED;
  const char *reason = "timeout";
  bool mayBrake = true;
  int stableTicks = 0;
  if (vehicle.SetVelocityControlGround()) {
    reason = "mode_rejected";
    mayBrake = false;
  } else {
    while (Clock::now() - begin < std::chrono::seconds(40)) {
      const auto now = Clock::now();
      if (vehicle.VoiceControlLossCount() != authorityCount) {
        reason = "authority_lost";
        mayBrake = false;
        break;
      }
      VoiceFlightTelemetry state{};
      if (const char *error = CheckFlight(vehicle, state)) {
        reason = error;
        mayBrake = state.status == MAICRO_FLIGHT_STATUS_IN_AIR &&
            (state.displayMode == DJI_FC_SUBSCRIPTION_DISPLAY_MODE_P_GPS ||
             state.displayMode == DJI_FC_SUBSCRIPTION_DISPLAY_MODE_NAVI_SDK_CTRL);
        break;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (goal_.cancel) {
          phase = Phase::CANCELED;
          reason = "client_cancel";
          break;
        }
        if (now >= goal_.lease) { reason = "client_lease_expired"; break; }
        goal_.reason = "controlling";
      }
      if (worker.HasPending()) { reason = "mission_preempted"; break; }
      double x = 0, y = 0, z = 0, yaw = 0;
      bool reached = false;
      if (request.kind == "hover") {
        reached = std::chrono::duration<double>(now - begin).count() >= request.x;
      } else if (request.kind == "rotate") {
        turnedDeg += std::remainder(state.yawDeg - previousYaw, 360.0);
        previousYaw = state.yawDeg;
        const double error = -request.x / kRadiansPerDegree - turnedDeg;
        reached = std::abs(error) <= 2.0;
        if (!reached) yaw = Limit(error, 15.0);
      } else {
        const double north = (state.position.latitude - initial.position.latitude) *
            kRadiansPerDegree * kEarthRadius;
        const double east = std::remainder(state.position.longitude - initial.position.longitude, 360.0) *
            kRadiansPerDegree * kEarthRadius * std::cos(initial.position.latitude * kRadiansPerDegree);
        // Only control the axes requested by this goal. Zero-velocity stable
        // control holds the other axes without chasing GPS drift after takeoff.
        x = horizontalRequested ? targetNorth - north : 0;
        y = horizontalRequested ? targetEast - east : 0;
        // POSITION_FUSED.altitude is GPS ellipsoid height, not the fused
        // altitude used by the flight controller's vertical stabilization.
        z = verticalRequested ? targetAltitude - state.altitude : 0;
        const double horizontal = std::hypot(x, y);
        reached = horizontal <= 0.35 && std::abs(z) <= 0.25;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          goal_.measured=true;goal_.altitude=state.altitude;goal_.targetAltitude=targetAltitude;
          goal_.horizontalError=horizontal;goal_.verticalError=z;
        }
        if (now-lastProgress>=std::chrono::seconds(1)) {
          lastProgress=now;
          MAICRO_INFO("ROS_MOTION_PROGRESS id=%s h_error=%.3f z_error=%.3f altitude=%.3f target=%.3f source=altitude_fused",
                      request.id.c_str(),horizontal,z,state.altitude,targetAltitude);
        }
        // Fixed requested speeds until each axis reaches its arrival tolerance.
        // Horizontal direction remains normalized, including diagonal moves.
        const auto velocity=FixedMotionVelocity(x,y,z);
        x=velocity.x;y=velocity.y;z=velocity.z;
      }
      stableTicks = reached ? stableTicks + 1 : 0;
      if (vehicle.FeedVelocityVector(reached ? 0 : x, reached ? 0 : y,
                                     reached ? 0 : z, reached ? 0 : yaw)) {
        reason = "joystick_rejected";
        break;
      }
      if (stableTicks >= 6) { phase = Phase::SUCCEEDED; reason = "completed"; break; }
      if (!worker.SleepMs(50)) { reason = "mission_preempted"; break; }
    }
  }
  if (mayBrake && vehicle.VoiceControlLossCount() == authorityCount &&
      vehicle.FeedVelocityVector(0, 0, 0, 0)) {
    phase = Phase::ABORTED;
    reason = "stop_unconfirmed";
  }
  if (vehicle.VoiceControlLossCount() == authorityCount && vehicle.StopFlightControl()) {
    phase = Phase::ABORTED;
    reason = "release_unconfirmed";
  }
  finish(phase, reason);
}
}  // namespace maicro
