#include "mop/RosMotion.h"
#include "mop/MotionTiming.h"
#include "mop/MotionTrace.h"
#include "mop/VerticalProgress.h"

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
  if (vehicle.UplinkBlocked()) return "psdk_uplink_blocked";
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
  out << ",\"queued_mono_ns\":" << goal_.queuedNs << ",\"worker_mono_ns\":" << goal_.workerNs
      << ",\"authority_mono_ns\":" << goal_.authorityNs << ",\"first_command_mono_ns\":" << goal_.firstCommandNs
      << ",\"first_motion_mono_ns\":" << goal_.firstMotionNs
      << ",\"motion_observation_available\":" << (goal_.motionObservationAvailable?"true":"false");
  out<<",\"waypoint_count\":"<<goal_.path.size()<<",\"waypoint_index\":"<<goal_.waypointIndex
     <<",\"waypoint_mono_ns\":"<<goal_.waypointNs;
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
  if(cmd=="MOTION_ALTITUDE_PREPARE") {
    double altitude=0,delta=0;
    if(!(args>>altitude>>delta) || (args>>extra) || !std::isfinite(altitude) || !std::isfinite(delta) ||
       std::abs(altitude)>20000 || std::abs(delta)>10 || std::abs(delta)<.01)return Rejected("invalid_altitude_target");
    if(Active())return Rejected("flight_controller_busy");
    preparedAltitude_.id=id;preparedAltitude_.altitude=altitude;preparedAltitude_.delta=delta;
    preparedAltitude_.deadline=now+std::chrono::seconds(8);
    return "{\"accepted\":true,\"phase\":\"prepared\"}\n";
  }
  if(cmd=="MOTION_CANCEL" && id==preparedAltitude_.id) {
    if(args>>extra)return Rejected("invalid_request");
    preparedAltitude_=PreparedAltitude{};
    return "{\"accepted\":true,\"phase\":\"canceled\",\"reason\":\"prepared_cancelled\"}\n";
  }
  if(cmd=="MOTION_PATH_PREPARE") {
    size_t count=0;if(!(args>>count)||count!=4)return Rejected("invalid_square_path");
    std::vector<MotionVector> legs(count);
    for(auto &leg:legs)if(!(args>>leg.x>>leg.y>>leg.z))return Rejected("invalid_square_path");
    if((args>>extra)||!IsContinuousSquare(legs))return Rejected("invalid_square_path");
    if(Active())return Rejected("flight_controller_busy");
    prepared_.id=id;prepared_.legs=std::move(legs);prepared_.deadline=now+std::chrono::seconds(8);
    return "{\"accepted\":true,\"phase\":\"prepared\",\"waypoint_count\":4}\n";
  }
  if(cmd=="MOTION_CANCEL" && id==prepared_.id) {
    if(args>>extra)return Rejected("invalid_request");
    prepared_=PreparedPath{};
    return "{\"accepted\":true,\"phase\":\"canceled\",\"reason\":\"prepared_cancelled\"}\n";
  }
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
      // Public relative moves remain capped at 3 m in the planner. Internal
      // takeoff continuation can reach the requested 0.5--10 m target in one
      // vertical goal instead of braking/releasing control every 3 m.
      std::abs(candidate.z) <= (candidate.x==0 && candidate.y==0 && candidate.z>0 ? 10 : 3) && std::hypot(std::hypot(candidate.x, candidate.y), candidate.z) >= 0.5;
  const bool altitudeMove=id==preparedAltitude_.id && candidate.kind=="move" && candidate.x==0 && candidate.y==0 &&
      std::abs(candidate.z-preparedAltitude_.delta)<1e-6;
  if (!hover && !rotate && !move && !altitudeMove) return Rejected("invalid_goal");
  if (id == goal_.id) return Reply();
  if (Active()) return Rejected("flight_controller_busy");
  VoiceFlightTelemetry state{};
  if (const char *reason = CheckFlight(vehicle, state)) return Rejected(reason);
  if(id==preparedAltitude_.id) {
    if(now>=preparedAltitude_.deadline)return Rejected("prepared_altitude_expired");
    if(!altitudeMove || std::abs(preparedAltitude_.altitude-state.altitude)>10)return Rejected("prepared_altitude_mismatch");
    candidate.absoluteAltitude=true;candidate.requestedAltitude=preparedAltitude_.altitude;
  }
  if(id==prepared_.id) {
    if(now>=prepared_.deadline)return Rejected("prepared_path_expired");
    const auto &first=prepared_.legs.front();
    if(candidate.kind!="move" || std::abs(candidate.x-first.x)>1e-6 || std::abs(candidate.y-first.y)>1e-6 ||
       std::abs(candidate.z-first.z)>1e-6)return Rejected("prepared_path_mismatch");
    candidate.path=prepared_.legs;
  }
  if (!flight.PostRosCommand(FlightCmd::ROS_MOTION)) return Rejected("flight_controller_busy");
  if(id==prepared_.id)prepared_=PreparedPath{};
  if(id==preparedAltitude_.id)preparedAltitude_=PreparedAltitude{};
  candidate.id = id;
  candidate.phase = Phase::QUEUED;
  candidate.reason = "queued";
  candidate.lease = now + kLease;
  candidate.queuedNs=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  goal_ = std::move(candidate);
  return Reply();
}

void RosMotion::Run(VehicleBase &vehicle, TaskWorker &worker) {
  RequestData request;
  {
    std::lock_guard<std::mutex> lock(mutex_);ExpireQueued(Clock::now());
    if(goal_.phase!=Phase::QUEUED)return;
    goal_.phase=Phase::RUNNING;goal_.reason="obtaining_authority";
    goal_.workerNs=MotionTrace::Now();request=goal_;
  }
  auto &trace=MotionTrace::Instance();
  auto finish=[&](Phase phase,const char *reason) {
    std::lock_guard<std::mutex> lock(mutex_);goal_.phase=phase;goal_.reason=reason;
    if(phase==Phase::SUCCEEDED && !goal_.path.empty())goal_.waypointIndex=goal_.path.size();
    MAICRO_INFO("ROS_MOTION_RESULT id=%s kind=%s reason=%s h_error=%.3f z_error=%.3f altitude=%.3f target=%.3f source=altitude_fused",
      goal_.id.c_str(),goal_.kind.c_str(),reason,goal_.horizontalError,goal_.verticalError,goal_.altitude,goal_.targetAltitude);
    trace.Push(request.id,"motion.finish",MotionTrace::Now(),std::string(",\"reason\":\"")+reason+"\",\"waypoint_count\":"+std::to_string(request.path.size())+
               ",\"waypoints_completed\":"+std::to_string(goal_.waypointIndex));
  };
  VoiceFlightTelemetry initial{};
  if(const char *error=CheckFlight(vehicle,initial)){finish(Phase::ABORTED,error);return;}
  const auto authorityCount=vehicle.VoiceControlLossCount();
  if(worker.HasPending()){finish(Phase::ABORTED,"mission_preempted");return;}
  const auto obtainStart=MotionTrace::Now();
  const auto authorityCode=vehicle.StartFlightControl();
  trace.Push(request.id,"motion.authority",MotionTrace::Now(),",\"sdk_return_code\":"+std::to_string(authorityCode)+
    ",\"sdk_call_ms\":"+std::to_string((MotionTrace::Now()-obtainStart)/1e6));
  if(authorityCode){
    finish(Phase::ABORTED,vehicle.UplinkBlocked()?"psdk_uplink_blocked":"authority_unavailable");
    return;
  }
  const auto begin=Clock::now();
  {std::lock_guard<std::mutex> lock(mutex_);goal_.authorityNs=MotionTrace::Now();}
  const bool path=!request.path.empty();
  const bool horizontalRequested=std::hypot(request.x,request.y)>1e-6 || path;
  const bool verticalRequested=std::abs(request.z)>1e-6 || request.absoluteAltitude;
  const double targetAltitude=request.absoluteAltitude?request.requestedAltitude:initial.altitude+request.z;
  const double targetNorth=request.x*std::cos(initial.yawDeg*kRadiansPerDegree)+request.y*std::sin(initial.yawDeg*kRadiansPerDegree);
  const double targetEast=request.x*std::sin(initial.yawDeg*kRadiansPerDegree)-request.y*std::cos(initial.yawDeg*kRadiansPerDegree);
  SquareTrajectory trajectory(request.path,initial.yawDeg*kRadiansPerDegree);
  MotionRamp ramp;
  if(initial.velocityValid && MotionTrace::Now()-initial.velocityMonoNs>=0 && MotionTrace::Now()-initial.velocityMonoNs<600000000) {
    if(horizontalRequested || request.kind=="hover") {
      const double speed=std::hypot(initial.velocityNorth,initial.velocityEast);
      if(std::isfinite(speed)) {const double scale=speed>2?2/speed:1;ramp.command.x=initial.velocityNorth*scale;ramp.command.y=initial.velocityEast*scale;}
    }
    if(verticalRequested && std::isfinite(initial.velocityUp))ramp.command.z=InitialVerticalCommand(initial.velocityUp,targetAltitude-initial.altitude);
    else if(request.kind=="hover" && std::isfinite(initial.velocityUp))ramp.command.z=MotionClamp(initial.velocityUp,1);
  }
  ArrivalAxis horizontalArrival,verticalArrival,yawArrival;
  MotionObservation observation;
  VerticalProgress verticalProgress;
  double previousYaw=initial.yawDeg,turnedDeg=0,diagnosticYaw=initial.yawDeg;
  int64_t diagnosticYawNs=initial.attitudeMonoNs,firstCommandNs=0;
  auto previousTick=begin-std::chrono::milliseconds(50),nextTick=begin,lastProgress=begin;
  auto waypointStart=begin,hoverStart=Clock::time_point{};
  Phase phase=Phase::ABORTED;const char *reason="timeout";bool mayBrake=true;
  int stableTicks=0;uint64_t sequence=0;
  MAICRO_INFO("ROS_MOTION_START id=%s kind=%s x=%.3f y=%.3f z=%.3f altitude=%.3f target=%.3f waypoints=%zu profile=proportional_acceleration",
    request.id.c_str(),request.kind.c_str(),request.x,request.y,request.z,initial.altitude,targetAltitude,request.path.size());
  const auto modeCode=vehicle.SetVelocityControlGround();
  trace.Push(request.id,"motion.mode",MotionTrace::Now(),",\"sdk_return_code\":"+std::to_string(modeCode));
  if(modeCode){reason="mode_rejected";mayBrake=false;}
  else while(Clock::now()-waypointStart<std::chrono::seconds(40)) {
    const auto now=Clock::now();const auto tickNs=MotionTrace::Now();
    const double elapsed=std::chrono::duration<double>(now-previousTick).count();previousTick=now;
    if(vehicle.VoiceControlLossCount()!=authorityCount){reason="authority_lost";mayBrake=false;break;}
    if(sequence && elapsed>=.40){reason="control_tick_stalled";break;}
    VoiceFlightTelemetry state{};
    const auto readStart=MotionTrace::Now();
    if(const char *error=CheckFlight(vehicle,state)) {
      reason=error;mayBrake=state.status==MAICRO_FLIGHT_STATUS_IN_AIR &&
        (state.displayMode==DJI_FC_SUBSCRIPTION_DISPLAY_MODE_P_GPS || state.displayMode==DJI_FC_SUBSCRIPTION_DISPLAY_MODE_NAVI_SDK_CTRL);break;
    }
    const auto telemetryNow=MotionTrace::Now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(goal_.cancel){phase=Phase::CANCELED;reason="client_cancel";break;}
      if(now>=goal_.lease){reason="client_lease_expired";break;}
      goal_.reason="controlling";
    }
    if(worker.HasPending()){reason="mission_preempted";break;}
    const bool velocityFresh=state.velocityValid && state.velocityMonoNs>0 && telemetryNow>=state.velocityMonoNs && telemetryNow-state.velocityMonoNs<600000000 &&
      std::isfinite(state.velocityNorth)&&std::isfinite(state.velocityEast)&&std::isfinite(state.velocityUp);
    double actualYawRate=0;bool attitudeFresh=false;
    if(state.attitudeMonoNs>diagnosticYawNs) {
      actualYawRate=std::remainder(state.yawDeg-diagnosticYaw,360.0)/((state.attitudeMonoNs-diagnosticYawNs)/1e9);
      diagnosticYaw=state.yawDeg;diagnosticYawNs=state.attitudeMonoNs;attitudeFresh=true;
    }
    double observedSpeed=0;int64_t sampleNs=0;bool observationAvailable=false;
    if(request.kind=="rotate" && attitudeFresh){observedSpeed=std::abs(actualYawRate);sampleNs=state.attitudeMonoNs;observationAvailable=true;}
    else if(request.kind=="move" && velocityFresh) {
      if(horizontalRequested)observedSpeed=std::hypot(state.velocityNorth,state.velocityEast);
      if(verticalRequested)observedSpeed=std::max(observedSpeed,static_cast<double>(std::abs(state.velocityUp)));
      sampleNs=state.velocityMonoNs;observationAvailable=true;
    }
    if(observationAvailable && firstCommandNs>0 && sampleNs>=firstCommandNs) {
      const auto onset=observation.Update(observedSpeed,sampleNs,request.kind=="rotate"?3.0:.2);
      std::lock_guard<std::mutex> lock(mutex_);goal_.motionObservationAvailable=true;
      if(onset&&!goal_.firstMotionNs){goal_.firstMotionNs=onset;
        MAICRO_INFO("ROS_MOTION_OBSERVED id=%s mono_ns=%lld speed=%.3f confirm_ms=150",request.id.c_str(),static_cast<long long>(onset),observedSpeed);}
    }
    MotionVector desired;double horizontalError=0,verticalError=0,yawError=0;bool reached=false;
    const double north=(state.position.latitude-initial.position.latitude)*kRadiansPerDegree*kEarthRadius;
    const double east=std::remainder(state.position.longitude-initial.position.longitude,360.0)*kRadiansPerDegree*kEarthRadius*std::cos(initial.position.latitude*kRadiansPerDegree);
    if(request.kind=="hover") {
      const bool stopped=std::hypot(ramp.command.x,ramp.command.y)<.05 && std::abs(ramp.command.z)<.05 &&
                         (!velocityFresh || std::hypot(state.velocityNorth,state.velocityEast)<.2 && std::abs(state.velocityUp)<.15);
      if(stopped && hoverStart==Clock::time_point{})hoverStart=now;
      if(!stopped)hoverStart=Clock::time_point{};
      reached=hoverStart!=Clock::time_point{} && std::chrono::duration<double>(now-hoverStart).count()>=request.x;
    } else if(request.kind=="rotate") {
      turnedDeg+=std::remainder(state.yawDeg-previousYaw,360.0);previousYaw=state.yawDeg;
      yawError=-request.x/kRadiansPerDegree-turnedDeg;
      reached=yawArrival.Update(yawError,2,3);
      if(!reached)desired.yaw=MotionClamp(yawError,15);
    } else {
      if(path) {
        const auto oldIndex=trajectory.index;desired=trajectory.Target(north,east,horizontalError);
        if(oldIndex!=trajectory.index) {
          waypointStart=now;
          {std::lock_guard<std::mutex> lock(mutex_);goal_.waypointIndex=trajectory.index;goal_.waypointNs=tickNs;}
          trace.Push(request.id,"motion.waypoint",tickNs,",\"waypoint_index\":"+std::to_string(trajectory.index)+",\"continuous\":true");
        }
        if(trajectory.index+1==trajectory.points.size()) {
          reached=horizontalArrival.Update(horizontalError,.35,.55);
          const auto &endpoint=trajectory.points.back();
          desired=reached?MotionVector{}:EndpointVelocity(endpoint.x-north,endpoint.y-east,ramp.command,
                                                         state.velocityNorth,state.velocityEast,velocityFresh);
        }
      } else {
        const double x=horizontalRequested?targetNorth-north:0,y=horizontalRequested?targetEast-east:0;
        verticalError=verticalRequested?targetAltitude-state.altitude:0;horizontalError=std::hypot(x,y);
        const bool horizontalDone=horizontalArrival.Update(horizontalError,.35,.55);
        const bool verticalDone=verticalArrival.Update(verticalError,.25,.4);
        desired=ProportionalVelocity(horizontalDone?0:x,horizontalDone?0:y,verticalDone?0:verticalError);
        if(horizontalRequested && !horizontalDone) {
          const auto horizontal=EndpointVelocity(x,y,ramp.command,state.velocityNorth,state.velocityEast,velocityFresh);
          desired.x=horizontal.x;desired.y=horizontal.y;
        }
        if(verticalRequested && !verticalDone)
          desired.z=VerticalEndpointVelocity(verticalError,ramp.command.z,state.velocityUp,velocityFresh);
        reached=horizontalDone&&verticalDone;
      }
      {std::lock_guard<std::mutex> lock(mutex_);goal_.measured=true;goal_.altitude=state.altitude;goal_.targetAltitude=targetAltitude;
       goal_.horizontalError=horizontalError;goal_.verticalError=verticalError;}
      if(now-lastProgress>=std::chrono::seconds(1)){lastProgress=now;
        MAICRO_INFO("ROS_MOTION_PROGRESS id=%s h_error=%.3f z_error=%.3f altitude=%.3f target=%.3f waypoint=%zu",
          request.id.c_str(),horizontalError,verticalError,state.altitude,targetAltitude,path?trajectory.index:0);}
    }
    const auto command=ramp.Update(desired,elapsed);
    if(verticalRequested && !horizontalRequested && verticalProgress.Update(verticalError,command.z,tickNs,reached)) {
      reason="vertical_no_progress";
      trace.Push(request.id,"motion.no_progress",tickNs,",\"vertical_error_m\":"+std::to_string(verticalError)+
        ",\"command_up_mps\":"+std::to_string(command.z)+",\"actual_up_mps\":"+(velocityFresh?std::to_string(state.velocityUp):"null")+
        ",\"progress_m\":"+std::to_string(verticalProgress.anchorError-verticalProgress.bestError)+
        ",\"window_ms\":"+std::to_string((tickNs-verticalProgress.since)/1e6));
      break;
    }
    bool settled=std::hypot(command.x,command.y)<.05 && std::abs(command.z)<.05 && std::abs(command.yaw)<.2;
    if(request.absoluteAltitude && !velocityFresh)settled=false;
    if(velocityFresh) {
      if(horizontalRequested||request.kind=="hover")settled=settled&&std::hypot(state.velocityNorth,state.velocityEast)<.2;
      if(verticalRequested||request.kind=="hover")settled=settled&&std::abs(state.velocityUp)<.15;
    }
    if(request.kind=="rotate" && attitudeFresh)settled=settled&&std::abs(actualYawRate)<2;
    stableTicks=reached&&settled?stableTicks+1:0;
    ++sequence;
    std::ostringstream fields;fields.imbue(std::locale::classic());fields<<std::setprecision(9)
      <<",\"sequence\":"<<sequence<<",\"kind\":\""<<request.kind<<"\",\"waypoint_index\":"<<(path?trajectory.index:0)
      <<",\"waypoint_count\":"<<request.path.size()<<",\"display_mode\":"<<static_cast<unsigned>(state.displayMode)
      <<",\"flight_state\":"<<static_cast<unsigned>(state.status)<<",\"command_neu_mps\":["<<command.x<<","<<command.y<<","<<command.z<<"]"
      <<",\"desired_neu_mps\":["<<desired.x<<","<<desired.y<<","<<desired.z<<"],\"yaw_rate_dps\":"<<command.yaw
      <<",\"state_read_ms\":"<<(telemetryNow-readStart)/1e6<<",\"sample_read_mono_ns\":"<<telemetryNow
      <<",\"velocity_valid\":"<<(velocityFresh?"true":"false")<<",\"velocity_mono_ns\":"<<state.velocityMonoNs
      <<",\"actual_neu_mps\":";
    if(velocityFresh)fields<<"["<<state.velocityNorth<<","<<state.velocityEast<<","<<state.velocityUp<<"]";else fields<<"null";
    fields<<",\"horizontal_error_m\":"<<horizontalError<<",\"vertical_error_m\":"<<verticalError<<",\"yaw_error_deg\":"<<yawError
      <<",\"altitude_fused_m\":"<<state.altitude<<",\"tick_interval_ms\":"<<elapsed*1000<<",\"arrival_latched\":"<<(reached?"true":"false")
      <<",\"horizontal_endpoint_speed_cap_mps\":"<<EndpointSpeed(horizontalError)
      <<",\"horizontal_stop_distance_m\":"<<HorizontalStopDistance(std::max(std::hypot(command.x,command.y),
            velocityFresh?std::hypot(state.velocityNorth,state.velocityEast):0.0));
    trace.Push(request.id,"motion.command",MotionTrace::Now(),fields.str());
    if(vehicle.VoiceControlLossCount()!=authorityCount){reason="authority_lost";mayBrake=false;break;}
    const auto sendStart=MotionTrace::Now();
    if(sendStart-tickNs>=400000000){reason="control_tick_stalled";break;}
    const auto code=vehicle.FeedVelocityVector(command.x,command.y,command.z,command.yaw);
    const auto sendEnd=MotionTrace::Now();
    trace.Push(request.id,"motion.command.result",sendEnd,",\"sequence\":"+std::to_string(sequence)+",\"sdk_return_code\":"+std::to_string(code)+
      ",\"send_start_mono_ns\":"+std::to_string(sendStart)+",\"sdk_call_ms\":"+std::to_string((sendEnd-sendStart)/1e6));
    if(sendEnd-sendStart>=400000000 || vehicle.UplinkBlocked()){reason="joystick_send_stalled";break;}
    if(code){reason="joystick_rejected";break;}
    if(!firstCommandNs){firstCommandNs=sendEnd;std::lock_guard<std::mutex> lock(mutex_);goal_.firstCommandNs=sendEnd;
      MAICRO_INFO("ROS_MOTION_FIRST_COMMAND id=%s mono_ns=%lld vx=%.3f vy=%.3f vz=%.3f yaw_rate=%.3f",request.id.c_str(),static_cast<long long>(sendEnd),command.x,command.y,command.z,command.yaw);}
    if(stableTicks>=6){phase=Phase::SUCCEEDED;reason="completed";break;}
    nextTick+=std::chrono::milliseconds(50);
    // Skip missed slots. Never burst old setpoints into a recovering linker.
    const auto afterSend=Clock::now();
    if(afterSend>=nextTick)nextTick=afterSend+std::chrono::milliseconds(50);
    const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(nextTick-Clock::now()).count();
    if(remaining>0 && !worker.SleepMs(static_cast<uint32_t>(remaining))){reason="mission_preempted";break;}
  }
  if(mayBrake && vehicle.VoiceControlLossCount()==authorityCount) {
    const auto stopStart=MotionTrace::Now();
    const auto code=vehicle.FeedVelocityVector(0,0,0,0);
    trace.Push(request.id,"motion.stop",MotionTrace::Now(),",\"sdk_return_code\":"+std::to_string(code));
    if(code || MotionTrace::Now()-stopStart>=400000000){phase=Phase::ABORTED;reason="stop_unconfirmed";}
  }
  if(vehicle.VoiceControlLossCount()==authorityCount) {
    const auto releaseStart=MotionTrace::Now();
    const auto code=vehicle.StopFlightControl();
    trace.Push(request.id,"motion.release",MotionTrace::Now(),",\"sdk_return_code\":"+std::to_string(code)+
      ",\"sdk_call_ms\":"+std::to_string((MotionTrace::Now()-releaseStart)/1e6));
    if(code){phase=Phase::ABORTED;reason="release_unconfirmed";}
  } else if(phase==Phase::SUCCEEDED){phase=Phase::ABORTED;reason="authority_lost";}
  finish(phase,reason);
}
} // namespace maicro
