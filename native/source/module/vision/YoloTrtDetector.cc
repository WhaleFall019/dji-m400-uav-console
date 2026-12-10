#include "vision/YoloTrtDetector.h"
#include "vision/FollowBackendApi.h"
#include "MaicroLogger.inl"
#include "dji_liveview.h"
#include <dlfcn.h>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <limits.h>
namespace maicro {
struct YoloTrtDetector::Impl {
  void *library=nullptr,*context=nullptr;
  decltype(&m3_backend_create) create=nullptr;
  decltype(&m3_backend_destroy) destroy=nullptr;
  decltype(&m3_backend_bgr) bgr=nullptr;
  decltype(&m3_backend_h264) h264=nullptr;
  decltype(&m3_backend_reset_decoder) reset=nullptr;
  decltype(&m3_backend_error) error=nullptr;
};
YoloTrtDetector::YoloTrtDetector():impl_(new Impl){}
YoloTrtDetector::~YoloTrtDetector(){Shutdown();}
bool YoloTrtDetector::HasInference()const{return ready_;}
bool YoloTrtDetector::Ready()const{return ready_;}
void YoloTrtDetector::SetConfThreshold(float v){conf_=v;}
void YoloTrtDetector::SetNmsThreshold(float v){nms_=v;}
int YoloTrtDetector::Init(const std::string&engine,const std::string&labels){
  Shutdown();
  if(registerLabels_){
    static const char* names[]={"car","truck","bus","person","bicycle"};
    const auto rc=DjiLiveview_RegUserAiTargetLableList(5,names);
    if(rc)MAICRO_WARN("FOLLOW_BACKEND_V1 optional Pilot label registration failed=0x%llx",(unsigned long long)rc);
  }
  char resolved[PATH_MAX];
  const std::string logical="/home/dji/m3_follow_runtime/current";
  if(!realpath(logical.c_str(),resolved)){MAICRO_ERROR("FOLLOW_BACKEND_V1 runtime not prepared");return -1;}
  const std::string root=resolved,library=root+"/lib/libm3_follow_backend.so";const char*path=library.c_str();
  impl_->library=dlopen(path,RTLD_NOW|RTLD_LOCAL);
  if(!impl_->library){MAICRO_ERROR("FOLLOW_BACKEND_V1 dlopen %s: %s",path,dlerror());return -1;}
  auto abi=(decltype(&m3_backend_abi))dlsym(impl_->library,"m3_backend_abi");
  impl_->create=(decltype(impl_->create))dlsym(impl_->library,"m3_backend_create");
  impl_->destroy=(decltype(impl_->destroy))dlsym(impl_->library,"m3_backend_destroy");
  impl_->bgr=(decltype(impl_->bgr))dlsym(impl_->library,"m3_backend_bgr");
  impl_->h264=(decltype(impl_->h264))dlsym(impl_->library,"m3_backend_h264");
  impl_->reset=(decltype(impl_->reset))dlsym(impl_->library,"m3_backend_reset_decoder");
  impl_->error=(decltype(impl_->error))dlsym(impl_->library,"m3_backend_error");
  if(!abi||abi()!=M3_FOLLOW_BACKEND_ABI||!impl_->create||!impl_->destroy||!impl_->bgr||!impl_->h264||!impl_->reset||!impl_->error){Shutdown();return -2;}
  const auto pinned=[&](const std::string&s){return s.compare(0,logical.size(),logical)==0?root+s.substr(logical.size()):s;};
  const auto pinnedEngine=pinned(engine),pinnedLabels=pinned(labels);
  impl_->context=impl_->create(pinnedEngine.c_str(),pinnedLabels.c_str(),conf_,nms_);
  if(!impl_->context){MAICRO_ERROR("FOLLOW_BACKEND_V1 engine init failed: %s",impl_->error(nullptr));Shutdown();return -3;}
  ready_=true;MAICRO_INFO("FOLLOW_BACKEND_V1 runtime ready engine=%s",engine.c_str());return 0;
}
void YoloTrtDetector::Shutdown(){
  ready_=false;if(impl_->context&&impl_->destroy)impl_->destroy(impl_->context);impl_->context=nullptr;
  if(impl_->library)dlclose(impl_->library);impl_->library=nullptr;
}
void YoloTrtDetector::ResetDecoder(){if(ready_)impl_->reset(impl_->context);}
namespace {
VisionFrameResult Convert(const M3FollowFrame&in,uint32_t id){
  VisionFrameResult out;out.frameId=id;out.imageWidth=in.width;out.imageHeight=in.height;out.captureMs=in.capture_ms;
  for(int i=0;i<in.count&&i<M3_FOLLOW_MAX_BOXES;++i){
    const auto&b=in.boxes[i];VisionDetection d;d.cx=b.cx;d.cy=b.cy;d.width=b.width;d.height=b.height;
    d.confidence=b.confidence;d.classId=b.class_id;d.imageWidth=in.width;d.imageHeight=in.height;
    d.djiType=b.class_id==0?VisionLabels::TYPE_PERSON:b.class_id==2?VisionLabels::TYPE_CAR:b.class_id==5?VisionLabels::TYPE_BUS:b.class_id==7?VisionLabels::TYPE_TRUCK:VisionLabels::TYPE_BICYCLE;
    d.feature.assign(b.feature,b.feature+M3_FOLLOW_FEATURES);out.detections.push_back(std::move(d));
  }
  return out;
}
}
VisionFrameResult YoloTrtDetector::Detect(const uint8_t*bgr,int w,int h,uint32_t id){
  if(!ready_||!bgr)return {};M3FollowFrame frame{};
  const auto stamp=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if(impl_->bgr(impl_->context,bgr,w,h,stamp,&frame)<0)throw std::runtime_error(impl_->error(impl_->context));
  return Convert(frame,id);
}
VisionFrameResult YoloTrtDetector::DetectH264(const uint8_t*bytes,uint32_t len,uint32_t id,uint64_t stamp){
  if(!ready_||!bytes)return {};M3FollowFrame frame{};
  if(impl_->h264(impl_->context,bytes,len,stamp,&frame)<0)throw std::runtime_error(impl_->error(impl_->context));
  return Convert(frame,id);
}
void *YoloTrtDetector::BuildPilotMeta(const VisionFrameResult &result) {
  const size_t n = result.detections.size();
  const int w = result.imageWidth;
  const int h = result.imageHeight;
  if (w <= 0 || h <= 0) return nullptr;

  // n==0 时也要分配基础结构(boxCount=0), 用于清框
  size_t bytes = sizeof(T_DjiLiveViewStandardMetaData);
  if (n > 1) bytes += sizeof(T_DjiLiveViewBoundingBox) * (n - 1);
  T_DjiLiveViewStandardMetaData *meta =
      (T_DjiLiveViewStandardMetaData *)malloc(bytes);
  if (!meta) return nullptr;
  memset(meta, 0, bytes);

  // boxCount 是 uint8_t, 超过 255 会截断; 截断比溢出安全
  meta->boxCount = (uint8_t)(n > 255 ? 255 : n);
  for (size_t i = 0; i < meta->boxCount; ++i) {
    const VisionDetection &d = result.detections[i];
    T_DjiLiveViewBoundingBox &b = meta->boxData[i];
    b.id = (uint16_t)i;
    b.type = d.djiType;
    b.state = 0;
    // 归一化并夹到 [0,10000]: 检测框可能略微出画, 不夹会溢出 uint16  wraps
    auto norm = [](float v, int span) -> uint16_t {
      if (span <= 0) return 0;
      float t = v / (float)span * 10000.0f;
      if (t < 0.0f) t = 0.0f;
      if (t > 10000.0f) t = 10000.0f;
      return (uint16_t)t;
    };
    b.box.cx = norm(d.cx, w);
    b.box.cy = norm(d.cy, h);
    b.box.w = norm(d.width, w);
    b.box.h = norm(d.height, h);
  }
  return meta;
}

}  // namespace maicro
