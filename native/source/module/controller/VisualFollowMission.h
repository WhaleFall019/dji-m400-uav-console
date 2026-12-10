#pragma once
#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include "controller/ControlHandover.h"
#include "controller/VisualFlightContext.h"
#include "controller/ReconPreparation.h"
#include "vision/VisualTrackStore.h"
namespace maicro {
inline bool FollowFlightMode(const VehicleTelemetry &t) {
  return t.displayMode==MAICRO_DISPLAY_MODE_P_GPS || t.displayMode==MAICRO_DISPLAY_MODE_NAVI_SDK_CTRL;
}
inline uint64_t FollowNowMs(){return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct FollowSettings {
  float speed=1.0f,heightFraction=0.35f;
  unsigned lossMs=3000;
  std::function<bool()> executionGuard;
  bool Valid()const{return std::isfinite(speed)&&std::isfinite(heightFraction)&&speed>=0.2f&&speed<=2.f&&heightFraction>=0.15f&&heightFraction<=0.65f&&lossMs<=3000;}
};
struct FollowMotion {
  VelocityVector velocity{};float pitchStep=0,yawStep=0;bool coast=false,hold=false,expired=false,overheadHold=false;
};
// Pure control law: world horizontal velocity only; image scale is not metres.
inline FollowMotion FollowControl(const VisualBox&box,uint64_t now,const FollowSettings&s,
                                  float cameraYaw,float bodyYaw,float lastSpeed,float lastBearing){
  FollowMotion out;
  if(now<box.seen){out.expired=true;return out;}
  const uint64_t age=now-box.seen;
  if(age>=s.lossMs){out.expired=true;return out;}
  float speed=0,bearing=cameraYaw+(box.x-0.5f)*65.f;
  if(age>300){out.coast=true;speed=std::min(0.3f,std::max(0.f,lastSpeed));bearing=lastBearing;}
  else {
    const float scale=std::max(box.h/s.heightFraction,box.w/0.70f);
    out.hold=scale>=1.f;
    speed=out.hold?0:s.speed*std::min(1.f,std::max(0.f,(1.f-scale)*1.6f));
    if(std::abs(box.x-0.5f)>0.30f)speed=0;
    out.pitchStep=std::max(-2.0f,std::min(2.0f,-(box.y-0.5f)*9.f));
    out.yawStep=std::max(-2.0f,std::min(2.0f,(box.x-0.5f)*9.f));
    out.velocity.yaw=std::max(-15.f,std::min(15.f,std::remainder(bearing-bodyYaw,360.f)*0.6f));
  }
  const float rad=bearing*3.14159265358979323846f/180.f;
  out.velocity.x=speed*std::cos(rad);out.velocity.y=speed*std::sin(rad);out.velocity.z=0;
  return out;
}

// Forward-facing FPV: use aircraft heading and image error, hold altitude, and
// do not issue gimbal commands or coast blindly after losing a fresh target.
inline FollowMotion FpvFollowControl(const VisualBox &box,uint64_t now,const FollowSettings &s,float bodyYaw) {
  FollowMotion out;
  if(now<box.seen || now-box.seen>=s.lossMs){out.expired=true;return out;}
  if(now-box.seen>300){out.hold=true;return out;}
  const float error=box.x-.5f;
  out.velocity.yaw=std::max(-12.f,std::min(12.f,error*24.f));
  const float scale=std::max(box.h/s.heightFraction,box.w/.70f);
  const bool clipped=box.y+box.h/2>=.95f || box.y-box.h/2<=.02f;
  out.hold=scale>=1.f || std::abs(error)>.12f || clipped;
  if(!out.hold){
    const float speed=s.speed*std::min(1.f,std::max(0.f,(1.f-scale)*1.6f));
    const float radians=bodyYaw*3.14159265358979323846f/180.f;
    out.velocity.x=speed*std::cos(radians);out.velocity.y=speed*std::sin(radians);
  }
  return out;
}
// Stateful per selected target. Image size alone is not a stopping condition
// near nadir: a person can become smaller as the aircraft passes overhead.
class FollowOverheadGuard {
 public:
  bool Held()const{return held_;}
  void Apply(FollowMotion&motion,const VisualBox&box,uint64_t now,float pitch){
    const bool fresh=now>=box.seen && now-box.seen<=300;
    if(pitch<=-85.f && box.y>0.5f){held_=true;centerSince_=lastCentered_=0;}
    if(!held_)return;
    const bool centered=fresh && pitch>=-80.f &&
        std::abs(box.x-0.5f)<=0.10f && std::abs(box.y-0.5f)<=0.10f;
    if(!centered){centerSince_=lastCentered_=0;}
    else if(box.seen!=lastCentered_){
      if(!centerSince_)centerSince_=box.seen;
      lastCentered_=box.seen;
      if(box.seen>=centerSince_ && box.seen-centerSince_>=300){
        held_=false;centerSince_=lastCentered_=0;return;
      }
    }
    // Apply AFTER normal tracking/coast computation, so neither a small box
    // nor the 3-second lost-target branch can restart horizontal motion.
    motion.velocity={};motion.hold=true;motion.coast=false;motion.overheadHold=true;
    if(!fresh)motion.pitchStep=motion.yawStep=0;
    else if(pitch<=-85.f && motion.pitchStep<0)motion.pitchStep=0;
  }
 private:
  bool held_=false;
  uint64_t centerSince_=0,lastCentered_=0;
};
class VisualFollowMission {
 public:
  using Event=std::function<void(const std::string&)>;
  void Configure(VisualFlightContext*ctx,VisualTrackStore*tracks){ctx_=ctx;tracks_=tracks;}
  void SetEvent(Event event){event_=std::move(event);}
  const char* Reserve(uint64_t epoch,uint64_t id,const FollowSettings&s){
    if(!ctx_||!tracks_||!s.Valid())return "follow_args";
    if(s.executionGuard&&!s.executionGuard())return "execution_mode_unavailable";
    VehicleTelemetry t{};
    if(!ctx_->Vehicle()->ReadTelemetry(t))return "telemetry";
    if(t.status!=MAICRO_FLIGHT_STATUS_IN_AIR)return "notinair";
    if(!FollowFlightMode(t))return "flight_mode";
    if(!tracks_->Select(epoch,id,FollowNowMs()))return "target_stale";
    {std::lock_guard<std::mutex> l(m_);id_=id;epoch_=epoch;settings_=s;recon_=false;}
    ++request_;lease_=FollowNowMs()+3500;active_=true;return nullptr;
  }
  const char* ReserveRecon(const ReconRequest&r,const FollowSettings&s){
    if(!ctx_||!tracks_||!r.Valid()||!s.Valid())return "follow_args";
    if(s.executionGuard&&!s.executionGuard())return "execution_mode_unavailable";
    VehicleTelemetry t{};if(!ctx_->Vehicle()->ReadTelemetry(t)||!std::isfinite(t.yawDeg))return "telemetry";
    if(t.status!=MAICRO_FLIGHT_STATUS_IN_AIR)return "notinair";
    if(!FollowFlightMode(t))return "flight_mode";
    tracks_->ClearSelection();
    {std::lock_guard<std::mutex>l(m_);id_=epoch_=0;settings_=s;recon_=true;reconRequest_=r;}
    ++request_;lease_=FollowNowMs()+3500;active_=true;return nullptr;
  }
  void Cancel(){active_=false;++request_;if(tracks_)tracks_->ClearSelection();}
  void KeepAlive(){if(active_)lease_=FollowNowMs()+3500;}
  bool Active()const{return active_.load();}
  void ReportStopped(){if(event_)event_("TRK,FOLLOW_EVT,STOPPED,0\n");}
  bool Run(){
    if(!active_||!ctx_||!tracks_)return false;
    const auto token=request_.load();auto*v=ctx_->Vehicle();uint64_t id,epoch;FollowSettings settings;
    bool recon=false;ReconRequest reconRequest;
    {std::lock_guard<std::mutex> l(m_);id=id_;epoch=epoch_;settings=settings_;recon=recon_;reconRequest=reconRequest_;}
    const auto ownerLoss=v->ControlLossCount();
    std::string phase;auto publish=[&](const std::string&s){if(s!=phase){phase=s;if(event_)event_("TRK,FOLLOW_EVT,"+s+","+std::to_string(id)+","+std::to_string(epoch)+"\n");}};
    auto done=[&](const char*reason,bool acquired){
      if(acquired && v->ControlLossCount()==ownerLoss && v->ControlOwnerSnapshot()==FlightControlOwner::PSDK){if(const char*error=StopAndReleaseControl(v,&ctx_->Worker()))reason=error;}
      if(token==request_.load()){active_=false;tracks_->ClearSelection();}publish(reason);return false;
    };
    VehicleTelemetry first{};
    if(settings.executionGuard&&!settings.executionGuard())return done("execution_mode_unavailable",false);
    if(!v->ReadTelemetry(first)||first.status!=MAICRO_FLIGHT_STATUS_IN_AIR)return done("telemetry",false);
    const auto loss=v->ControlLossCount();
    if(v->StartFlightControl())return done("authority",false);
    if(const char*err=WaitForTrackControl(v,&ctx_->Worker()))return done(err,true);
    if(v->SetVelocityControlGround())return done("mode",true);
    if(recon){
      auto check=[&]()->const char*{
        if(!active_||request_.load()!=token||ctx_->Worker().HasPending())return "STOPPED";
        if(FollowNowMs()>lease_.load())return "link_lost";
        if(settings.executionGuard&&!settings.executionGuard())return "execution_mode_unavailable";
        VehicleTelemetry t{};if(!v->ReadTelemetry(t))return "telemetry";
        if(t.status!=MAICRO_FLIGHT_STATUS_IN_AIR||t.landingCount!=first.landingCount)return "landed";
        if(!FollowFlightMode(t))return "flight_mode";
        if(v->ControlLossCount()!=loss||v->ControlOwnerSnapshot()!=FlightControlOwner::PSDK)return "authority";
        return nullptr;
      };
      const auto target=PrepareRecon(ctx_,tracks_,reconRequest,check,publish);
      if(target.error)return done(target.error,true);
      id=target.id;epoch=target.epoch;
      if(const char*e=check())return done(e,true);
      {std::lock_guard<std::mutex>l(m_);if(token==request_){id_=id;epoch_=epoch;recon_=false;}}
      publish("RECON_LOCKED");
      MAICRO_INFO("VOICE_RECON_V1 locked heading=%.1f id=%llu speed=%.2f goal=%.3f",reconRequest.heading,(unsigned long long)id,settings.speed,settings.heightFraction);
    }
    float previousSpeed=0,lastBearing=first.yawDeg;uint64_t lastGimbal=0,lastLog=0;unsigned rejected=0;
    FollowOverheadGuard overhead;
    bool loggedOverhead=false;
    while(active_&&request_.load()==token&&!ctx_->Worker().HasPending()){
      const uint64_t now=FollowNowMs();VehicleTelemetry t{};VisualBox target;
      if(now>lease_.load())return done("link_lost",true);
      if(settings.executionGuard&&!settings.executionGuard())return done("execution_mode_unavailable",true);
      if(!v->ReadTelemetry(t)||!std::isfinite(t.yawDeg))return done("telemetry",true);
      if(t.status!=MAICRO_FLIGHT_STATUS_IN_AIR||t.landingCount!=first.landingCount)return done("landed",true);
      if(!FollowFlightMode(t))return done("flight_mode",true);
      if(v->ControlLossCount()!=loss||v->ControlOwnerSnapshot()!=FlightControlOwner::PSDK)return done("authority",false);
      if(tracks_->Epoch()!=epoch)return done("stream_changed",true);
      if(!tracks_->Target(id,target))return done("target_lost",true);
      const bool fpv=!v->IsGimbalAvailable();
      S_MaicroGimbalAngles angle{};
      FollowMotion motion;
      if(fpv){angle.yaw=t.yawDeg;motion=FpvFollowControl(target,now,settings,t.yawDeg);}
      else {
        if(v->QueryTrackGimbalAngles(angle)||!std::isfinite(angle.yaw)||!std::isfinite(angle.pitch))return done("gimbal_telemetry",true);
        motion=FollowControl(target,now,settings,angle.yaw,t.yawDeg,previousSpeed,lastBearing);
        overhead.Apply(motion,target,now,angle.pitch);
      }
      if(overhead.Held()!=loggedOverhead){
        loggedOverhead=overhead.Held();
        MAICRO_WARN("FOLLOW_OVERHEAD_HOLD_V2 action=%s id=%llu pitch=%.2f cx=%.4f cy=%.4f height_fraction=%.4f age=%llu",
            loggedOverhead?"HOLD":"RESUME",(unsigned long long)id,angle.pitch,target.x,target.y,target.h,(unsigned long long)(now-target.seen));
      }
      if(motion.expired)return done("target_lost",true);
      if(v->FeedVelocity(motion.velocity,ScriptVelocityLimits()))return done("joystick",true);
      if(!motion.coast){previousSpeed=std::hypot(motion.velocity.x,motion.velocity.y);lastBearing=angle.yaw+(target.x-0.5f)*65.f;}
      publish(motion.coast?"COAST":motion.hold?"HOLD":"TRACKING");
      if(!fpv && !motion.coast && now-lastGimbal>=150 && (std::abs(motion.pitchStep)>0.08f||std::abs(motion.yawStep)>0.08f)){
        const auto rc=v->RotateGimbal(v->QueryGimbalMountPos(),motion.pitchStep,0,motion.yawStep,0.15f,true);lastGimbal=now;
        if(rc){++rejected;if(now-lastLog>=1000)MAICRO_WARN("VISUAL_FOLLOW_V1 gimbal rejected=0x%llx",(unsigned long long)rc);}
        else rejected=0;
        if(rejected>=10)return done("gimbal_authority",true);
      }
      if(now-lastLog>=1000){lastLog=now;MAICRO_INFO("VISUAL_FOLLOW_V1 id=%llu state=%s age=%llu speed=%.2f height_fraction=%.3f cx=%.4f cy=%.4f pitch=%.2f overhead_hold=%d",(unsigned long long)id,phase.c_str(),(unsigned long long)(now-target.seen),std::hypot(motion.velocity.x,motion.velocity.y),target.h,target.x,target.y,angle.pitch,motion.overheadHold?1:0);}
      if(!ctx_->Worker().SleepMs(50))break;
    }
    return done("STOPPED",true);
  }
 private:
  VisualFlightContext*ctx_=nullptr;VisualTrackStore*tracks_=nullptr;Event event_;std::atomic<bool>active_{false};
  mutable std::mutex m_;uint64_t id_=0,epoch_=0;FollowSettings settings_;
  bool recon_=false;ReconRequest reconRequest_;
  std::atomic<uint64_t>request_{0},lease_{0};
};
} // namespace maicro
