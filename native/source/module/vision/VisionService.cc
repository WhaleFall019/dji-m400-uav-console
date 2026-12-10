#include "vision/VisionService.h"
#include "MaicroLogger.inl"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
namespace maicro {
namespace {uint64_t Now(){return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}}
std::atomic<VisionService*>VisionService::instance_{nullptr};
VisionService::VisionService(){}
VisionService::~VisionService(){Shutdown();}
void VisionService::SetDetector(std::unique_ptr<VisionDetectorBase>d){detector_=std::move(d);}
void VisionService::SetResultCallback(VisionResultCallback c){std::lock_guard<std::mutex>l(callbackMutex_);result_=std::move(c);}
void VisionService::SetFollowResultCallback(VisionResultCallback c){std::lock_guard<std::mutex>l(callbackMutex_);followResult_=std::move(c);}
void VisionService::SetFrameCallback(VisionFrameCallback c){std::lock_guard<std::mutex>l(callbackMutex_);frameCallback_=std::move(c);}
void VisionService::Error(const std::string&s){std::lock_guard<std::mutex>l(errorMutex_);error_=s;}
int VisionService::Init(const VisionConfig&c){std::lock_guard<std::mutex>l(stateMutex_);if(!detector_)return -1;conf_=c;pos_=c.defaultCameraPosition;state_=VisionState::READY;return 0;}
void VisionService::StopLocked(){
 run_=false;stream_=false;frameCv_.notify_all();
 if(instance_.load()==this){
   // Both start entry points are covered by the SDK's common stop interface.
   const auto rc=h264_?DjiLiveview_StopStream(pos_,source_):DjiLiveview_StopImageStream(pos_,source_);(void)rc;
 }
 if(worker_.joinable())worker_.join();
 instance_=nullptr;std::lock_guard<std::mutex>f(frameMutex_);packets_.clear();queued_=0;latest_.clear();fresh_=false;
}
int VisionService::Start(E_DjiLiveViewCameraPosition pos,E_DjiLiveViewCameraSource source){
 std::lock_guard<std::mutex>l(stateMutex_);
 if(run_&&pos==pos_&&source==source_)return 0;
 if(run_||worker_.joinable())StopLocked();
 Error("");pos_=pos;source_=source;
 if(!liveviewInitialized_){
   const auto init=DjiLiveview_Init();
   if(init!=DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS){
     MAICRO_ERROR("FOLLOW_VIDEO_V1 liveview init failed=0x%llx",(unsigned long long)init);
     Error("liveview_init");return -3;
   }
   liveviewInitialized_=true;
 }
 if(!inference_){
   detector_->SetConfThreshold(conf_.confThreshold);detector_->SetNmsThreshold(conf_.nmsThreshold);
   if(detector_->Init(conf_.enginePath,conf_.labelsPath)){Error("backend_or_engine");return -1;}
   inference_=detector_->HasInference()&&detector_->Ready();
   if(!inference_){Error("inference_unavailable");return -1;}
 }
 detector_->ResetDecoder();instance_=this;run_=true;h264_=false;
 worker_=std::thread(&VisionService::WorkerLoop,this);
 auto rc=DjiLiveview_StartImageStream(pos_,source_,PIXFMT_RGB_PACKED,&VisionService::OnImageFrame);
 if(rc!=DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS){
   h264_=true;rc=DjiLiveview_StartStream(pos_,source_,&VisionService::OnH264Frame);
   if(rc!=DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS)rc=DjiLiveview_StartH264Stream(pos_,source_,&VisionService::OnH264Frame);
 }
 if(rc!=DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS){StopLocked();Error("stream_start");state_=VisionState::READY;return -2;}
 stream_=true;state_=VisionState::RUNNING;
 MAICRO_INFO("FOLLOW_VIDEO_V1 started pos=%d source=%d path=%s",(int)pos_,(int)source_,h264_?"h264_decode":"rgb");return 0;
}
int VisionService::Pause(){std::lock_guard<std::mutex>l(stateMutex_);StopLocked();state_=VisionState::PAUSED;return 0;}
int VisionService::Resume(){return Start(pos_,source_);}
void VisionService::Shutdown(){std::lock_guard<std::mutex>l(stateMutex_);StopLocked();if(detector_)detector_->Shutdown();if(liveviewInitialized_){DjiLiveview_Deinit();liveviewInitialized_=false;}inference_=false;state_=VisionState::STOPPED;}
void VisionService::OnImageFrame(E_DjiLiveViewCameraPosition,const uint8_t*data,uint32_t size,T_DjiLiveviewImageInfo info){
 auto*self=instance_.load();if(!self||!self->run_||!data)return;
 const int w=info.width,h=info.height;if(info.pixFmt!=PIXFMT_RGB_PACKED||w<=0||h<=0||w>4096||h>2160||size<(size_t)w*h*3)return;
 std::lock_guard<std::mutex>l(self->frameMutex_);if(self->fresh_)++self->dropped_;
 self->latest_.resize((size_t)w*h*3);
 std::memcpy(self->latest_.data(),data,self->latest_.size());
 self->width_=w;self->height_=h;self->frame_=info.frameId;self->stamp_=Now();self->fresh_=true;++self->received_;self->frameCv_.notify_one();
}
void VisionService::OnH264Frame(E_DjiLiveViewCameraPosition,const uint8_t*data,uint32_t size){
 auto*self=instance_.load();if(!self||!self->run_||!data||!size||size>2*1024*1024)return;
 const auto now=Now();std::lock_guard<std::mutex>l(self->frameMutex_);
 if(self->queued_+size>2*1024*1024||(!self->packets_.empty()&&now-self->packets_.front().stamp>250)){
   self->packets_.clear();self->queued_=0;self->resetDecoder_=true;++self->dropped_;
 }
 Packet p;p.stamp=now;p.data.assign(data,data+size);self->queued_+=size;self->packets_.push_back(std::move(p));
 self->h264Bytes_+=size;++self->h264Count_;++self->received_;self->frameCv_.notify_one();
}
void VisionService::WorkerLoop(){
 std::vector<uint8_t>local;uint64_t lastRgb=0;uint32_t rawId=0;
 while(run_){
   int w=0,h=0;uint32_t id=0;uint64_t stamp=0;std::deque<Packet>raw;bool reset=false;
   {std::unique_lock<std::mutex>l(frameMutex_);frameCv_.wait_for(l,std::chrono::milliseconds(100),[&]{return !run_||fresh_||!packets_.empty();});
    if(!run_)break;
    raw.swap(packets_);queued_=0;reset=resetDecoder_;resetDecoder_=false;
    if(fresh_){local.swap(latest_);w=width_;h=height_;id=frame_;stamp=stamp_;fresh_=false;}}
   try{
    if(reset)detector_->ResetDecoder();
    auto emit=[&](VisionFrameResult&r,uint64_t fallback){
      if(r.imageWidth<=0||r.imageHeight<=0)return;
      if(!r.captureMs)r.captureMs=fallback;
      const auto now=Now();if(now<r.captureMs||now-r.captureMs>500){++dropped_;return;}
      ++detected_;boxes_+=r.detections.size();
      if(conf_.perfLogEveryNFrames>0 && detected_.load()%(unsigned)conf_.perfLogEveryNFrames==0)MAICRO_INFO("FOLLOW_PERF_V1 detected=%llu dropped=%llu cost_ms=%lld age_ms=%llu",(unsigned long long)detected_.load(),(unsigned long long)dropped_.load(),(long long)r.costMs,(unsigned long long)(now-r.captureMs));
      if(conf_.sendPilotMeta && conf_.metaEveryNFrames>0 && detected_.load()%(unsigned)conf_.metaEveryNFrames==0){
        void*meta=detector_->BuildPilotMeta(r);
        if(meta){DjiLiveview_SendAiMetaToPilot(static_cast<T_DjiLiveViewStandardMetaData*>(meta));free(meta);}
      }
      std::lock_guard<std::mutex>l(callbackMutex_);
      if(conf_.enableResultCallback && result_)result_(r);
      if(followResult_)followResult_(r);
    };
    for(auto&packet:raw){
      if(!run_)break;if(Now()-packet.stamp>250){detector_->ResetDecoder();++dropped_;continue;}
      const auto begin=Now();auto r=detector_->DetectH264(packet.data.data(),packet.data.size(),++rawId,packet.stamp);r.costMs=Now()-begin;emit(r,packet.stamp);
    }
    if(w>0&&stamp>=lastRgb+100){
      for(size_t i=0;i<local.size();i+=3)std::swap(local[i],local[i+2]);
      lastRgb=stamp;const auto begin=Now();auto r=detector_->Detect(local.data(),w,h,id);r.captureMs=stamp;r.costMs=Now()-begin;
      {std::lock_guard<std::mutex>l(callbackMutex_);if(frameCallback_)frameCallback_(local.data(),w,h,id);}
      emit(r,stamp);
    }
   }catch(const std::exception&e){MAICRO_ERROR("FOLLOW_VIDEO_V1 inference exception %s",e.what());Error("inference_error");inference_=false;run_=false;state_=VisionState::PAUSED;}
 }
}
} // namespace maicro
