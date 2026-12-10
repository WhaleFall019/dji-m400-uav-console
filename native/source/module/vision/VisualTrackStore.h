#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <vector>
#include "vision/VisionTypes.h"

namespace maicro {
struct VisualBox {
  uint64_t id=0;
  int klass=-1;
  float x=0,y=0,w=0,h=0,confidence=0;
  float vx=0,vy=0;
  std::vector<float> feature;
  uint64_t seen=0;
};
struct VisualSnapshot {
  uint64_t epoch=0,stamp=0;
  uint32_t frame=0;
  int width=0,height=0;
  std::vector<VisualBox> boxes;
};
// All matching stays on the aircraft. A UI frame/box index is never reused as
// target identity; the stream epoch rejects dialogs from a previous stream.
class VisualTrackStore {
 public:
  void Reset(uint64_t epoch){std::lock_guard<std::mutex> l(m_);epoch_=epoch;next_=1;selected_=0;tracks_.clear();latest_={};latest_.epoch=epoch;}
  bool Select(uint64_t epoch,uint64_t id,uint64_t now){
    std::lock_guard<std::mutex> l(m_);
    if(epoch!=epoch_)return false;
    for(const auto &t:tracks_)if(t.id==id && now>=t.seen && now-t.seen<=700){selected_=id;return true;}
    return false;
  }
  void ClearSelection(){std::lock_guard<std::mutex> l(m_);selected_=0;}
  uint64_t Epoch()const{std::lock_guard<std::mutex>l(m_);return epoch_;}
  uint64_t Selected()const{std::lock_guard<std::mutex> l(m_);return selected_;}
  bool Target(uint64_t id,VisualBox &out)const{
    std::lock_guard<std::mutex> l(m_);for(const auto&t:tracks_)if(t.id==id){out=t;return true;}return false;
  }
  VisualSnapshot Snapshot()const{std::lock_guard<std::mutex> l(m_);return latest_;}
  static float Iou(const VisualBox&a,const VisualBox&b){
    const float w=std::max(0.f,std::min(a.x+a.w/2,b.x+b.w/2)-std::max(a.x-a.w/2,b.x-b.w/2));
    const float h=std::max(0.f,std::min(a.y+a.h/2,b.y+b.h/2)-std::max(a.y-a.h/2,b.y-b.h/2));
    const float overlap=w*h;return overlap/std::max(1e-8f,a.w*a.h+b.w*b.h-overlap);
  }
  static float Similarity(const std::vector<float>&a,const std::vector<float>&b){
    if(a.empty()||a.size()!=b.size())return -1;
    float dot=0,aa=0,bb=0;for(size_t i=0;i<a.size();++i){dot+=a[i]*b[i];aa+=a[i]*a[i];bb+=b[i]*b[i];}
    return aa>0&&bb>0?dot/std::sqrt(aa*bb):-1;
  }
  VisualSnapshot Update(const VisionFrameResult &frame,uint64_t now){
    std::lock_guard<std::mutex> l(m_);
    if(frame.imageWidth<=0||frame.imageHeight<=0 || (latest_.stamp && now<=latest_.stamp))return latest_;
    std::vector<VisualBox> observations;
    for(const auto&d:frame.detections){
      if(observations.size()>=32)break;
      if(!std::isfinite(d.cx)||!std::isfinite(d.cy)||!std::isfinite(d.width)||!std::isfinite(d.height)||
         !std::isfinite(d.confidence)||d.width<=1||d.height<=1||d.confidence<0.25f||d.classId!=0)continue;
      VisualBox b;b.klass=d.classId;b.x=d.cx/frame.imageWidth;b.y=d.cy/frame.imageHeight;
      b.w=d.width/frame.imageWidth;b.h=d.height/frame.imageHeight;b.confidence=d.confidence;b.feature=d.feature;b.seen=now;
      if(b.x<0||b.x>1||b.y<0||b.y>1||b.w>1.05f||b.h>1.05f)continue;
      observations.push_back(b);
    }
    std::stable_sort(tracks_.begin(),tracks_.end(),[&](const VisualBox&a,const VisualBox&b){return a.id==selected_ && b.id!=selected_;});
    std::vector<bool> used(observations.size(),false);
    for(auto&t:tracks_){
      if(now<t.seen||now-t.seen>3500)continue;
      const float dt=(now-t.seen)/1000.f;
      VisualBox predicted=t;predicted.x+=t.vx*std::min(dt,1.f);predicted.y+=t.vy*std::min(dt,1.f);
      float best=-1,second=-1;int chosen=-1;
      for(size_t i=0;i<observations.size();++i){
        if(used[i]||observations[i].klass!=t.klass)continue;
        const auto&b=observations[i];const float center=std::hypot(predicted.x-b.x,predicted.y-b.y);
        const float overlap=Iou(predicted,b);const float appearance=Similarity(t.feature,b.feature);
        if(b.w/t.w<0.35f||b.w/t.w>2.8f||b.h/t.h<0.35f||b.h/t.h>2.8f)continue;
        if(appearance>=0 && appearance<0.82f)continue;
        if(appearance<0 && (overlap<0.25f||center>0.10f))continue;
        if(center>std::min(0.32f,0.09f+dt*0.08f))continue;
        const float score=overlap*0.55f+std::max(0.f,appearance)*0.35f+std::max(0.f,1-center/0.32f)*0.10f;
        if(score>best){second=best;best=score;chosen=(int)i;}else second=std::max(second,score);
      }
      // Similar competing targets are treated as lost, never silently switched.
      if(chosen>=0 && (t.id!=selected_ || second<0 || best-second>=0.10f)){
        auto&b=observations[chosen];b.id=t.id;
        if(dt>0.01f&&dt<1.f){b.vx=std::max(-0.25f,std::min(0.25f,(b.x-t.x)/dt));b.vy=std::max(-0.25f,std::min(0.25f,(b.y-t.y)/dt));}
        t=b;used[chosen]=true;
      }
    }
    tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),[&](const VisualBox&t){return now>=t.seen&&now-t.seen>3500;}),tracks_.end());
    for(size_t i=0;i<observations.size();++i)if(!used[i]){observations[i].id=next_++;tracks_.push_back(observations[i]);}
    if(tracks_.size()>128){std::stable_sort(tracks_.begin(),tracks_.end(),[&](const VisualBox&a,const VisualBox&b){if((a.id==selected_)!=(b.id==selected_))return a.id==selected_;return a.seen>b.seen;});tracks_.resize(128);}
    latest_={};latest_.epoch=epoch_;latest_.stamp=now;latest_.frame=frame.frameId;latest_.width=frame.imageWidth;latest_.height=frame.imageHeight;
    latest_.boxes=std::move(observations);return latest_;
  }
 private:
  mutable std::mutex m_;uint64_t epoch_=0,next_=1,selected_=0;
  std::vector<VisualBox> tracks_;VisualSnapshot latest_;
};
} // namespace maicro
