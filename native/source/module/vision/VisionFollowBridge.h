#pragma once
#include <atomic>
#include <cstdio>
#include <functional>
#include <string>
#include <unistd.h>
#include "controller/FlightController.h"
#include "vision/VisionService.h"
#include "vision/VisualTrackStore.h"
namespace maicro {
// Owns GPU/stream transitions on a separate worker. MOP receive/voice threads
// only enqueue commands and read atomic or short-lock snapshots.
class VisionFollowBridge {
 public:
  using Send=std::function<void(const std::string&)>;
  void Configure(VisionService*v,FlightController*f,Send event,Send boxes){
    vision_=v;flight_=f;event_=std::move(event);boxes_=std::move(boxes);epoch_=FollowNowMs()*1000+(getpid()%1000);
    tracks_.Reset(epoch_);flight_->SetVisualTracker(&tracks_);
    flight_->SetFollowEvents([this](const std::string&s){if(event_)event_(s);});
    vision_->SetFollowResultCallback([this](const VisionFrameResult&r){
      if(!desired_)return;const auto now=FollowNowMs();const auto stamp=r.captureMs?r.captureMs:now;
      if(now<stamp||now-stamp>500)return;
      const auto frame=tracks_.Update(r,stamp);
      std::string line="VDET,"+std::to_string(frame.epoch)+","+std::to_string(frame.frame)+","+std::to_string(now-stamp)+","+std::to_string(frame.width)+","+std::to_string(frame.height)+","+std::to_string(frame.boxes.size());
      for(const auto&b:frame.boxes){char buf[144];snprintf(buf,sizeof(buf),",%llu,%d,%d,%d,%d,%d,%d",(unsigned long long)b.id,b.klass,(int)(b.x*10000),(int)(b.y*10000),(int)(b.w*10000),(int)(b.h*10000),(int)(b.confidence*100));line+=buf;}
      if(boxes_)boxes_(line+"\n");
    });
    control_.Start("vision-control",[this](int cmd){
      const auto token=control_.ExecutingToken();if(token!=generation_)return;
      if(cmd==1){
        if(vision_->IsRunning()&&vision_->HasInference()){Publish("DETECT_READY");return;}
        tracks_.Reset(++epoch_);Publish("DETECT_STARTING");
        const int rc=vision_->Start(vision_->DefaultPosition(),DJI_LIVEVIEW_CAMERA_SOURCE_DEFAULT);
        if(token!=generation_||!desired_){vision_->Pause();return;}
        Publish(rc?"DETECT_ERROR":"DETECT_READY");
      }else if(cmd==3){
        vision_->Pause();tracks_.Reset(++epoch_);Publish("DETECT_STARTING");
        const int rc=vision_->Start(vision_->DefaultPosition(),DJI_LIVEVIEW_CAMERA_SOURCE_DEFAULT);
        if(token!=generation_||!desired_){vision_->Pause();return;}
        reconState_=rc?-1:1;Publish(rc?"DETECT_ERROR":"DETECT_READY");
      }else {vision_->Pause();tracks_.Reset(++epoch_);Publish("DETECT_STOPPED");}
    });
  }
  void Enable(bool enabled){
    desired_=enabled;reconState_=-1;
    if(flight_&&(!enabled||!(vision_->IsRunning()&&vision_->HasInference())))flight_->RequestVisualFollowStop();
    const auto token=++generation_;control_.Post(enabled?1:2,token);
  }
  void Stop(){desired_=false;++generation_;if(flight_)flight_->RequestVisualFollowStop();control_.Stop();}
  uint64_t Epoch()const{return epoch_;}
  bool DetectionRequested()const{return desired_.load();}
  VisualSnapshot Snapshot()const{return tracks_.Snapshot();}
  uint64_t Selected()const{return tracks_.Selected();}
  const char*Start(uint64_t epoch,uint64_t id,const FollowSettings&s){
    if(!desired_||!vision_||!vision_->IsRunning()||!vision_->HasInference())return "follow_not_ready";
    return flight_->RequestVisualFollow(epoch,id,s);
  }
  const char*Recon(float heading,const FollowSettings&s){
    ReconRequest request;request.heading=heading;
    request.fpv=!flight_->Vehicle()->IsGimbalAvailable();
    request.beginDetection=[this]{desired_=true;reconState_=0;const auto token=++generation_;control_.Post(3,token);};
    request.detectionState=[this]{return desired_?reconState_.load():-1;};
    const char*error=flight_->RequestVisualRecon(request,s);
    if(!error){++generation_;reconState_=0;} // obsolete model jobs cannot cancel this newer flight request
    return error;
  }
  std::string Status()const{
    return std::to_string(epoch_.load())+","+(vision_->IsRunning()?"1":"0")+","+(vision_->HasInference()?"1":"0")+","+(flight_->IsVisualFollowing()?"1":"0")+","+std::to_string(tracks_.Selected())+","+vision_->LastError()+","+std::to_string(vision_->FramesDetected());
  }
 private:
  void Publish(const std::string&stage){if(event_)event_("TRK,FOLLOW_EVT,"+stage+",0,"+std::to_string(epoch_.load())+"\n");}
  VisionService*vision_=nullptr;FlightController*flight_=nullptr;Send event_,boxes_;TaskWorker control_;VisualTrackStore tracks_;
  std::atomic<bool>desired_{false};std::atomic<uint64_t>generation_{0},epoch_{0};
  std::atomic<int>reconState_{-1};
};
} // namespace maicro
