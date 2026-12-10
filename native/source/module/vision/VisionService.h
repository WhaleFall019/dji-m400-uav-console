#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "dji_liveview.h"
#include "vision/VisionDetectorBase.h"
namespace maicro {
using VisionResultCallback=std::function<void(const VisionFrameResult&)>;
using VisionFrameCallback=std::function<void(const uint8_t*,int,int,uint32_t)>;
struct VisionConfig {
 std::string enginePath,labelsPath;float confThreshold=0.25f,nmsThreshold=0.45f;
 int metaEveryNFrames=1,perfLogEveryNFrames=60;
 bool enableResultCallback=true,sendPilotMeta=false,registerPilotLabels=false,callLiveviewInit=false;
 E_DjiLiveViewCameraPosition defaultCameraPosition=DJI_LIVEVIEW_CAMERA_POSITION_NO_1;
};
class VisionService {
 public:
 VisionService();~VisionService();
 void SetDetector(std::unique_ptr<VisionDetectorBase>);
 int Init(const VisionConfig&); // Configuration only: no GPU work on app startup.
 int Start(E_DjiLiveViewCameraPosition,E_DjiLiveViewCameraSource);
 int Pause();int Resume();void Shutdown();
 VisionState State()const{return state_.load();}
 bool IsRunning()const{return state_==VisionState::RUNNING;}
 bool HasInference()const{return inference_.load();}
 std::string LastError()const{std::lock_guard<std::mutex>l(errorMutex_);return error_;}
 E_DjiLiveViewCameraPosition DefaultPosition()const{return conf_.defaultCameraPosition;}
 void SetResultCallback(VisionResultCallback);void SetFrameCallback(VisionFrameCallback);
 // Separate observer: following never replaces existing DET/MAP consumers.
 void SetFollowResultCallback(VisionResultCallback);
 uint64_t FramesReceived()const{return received_;}uint64_t FramesDetected()const{return detected_;}
 uint64_t FramesDropped()const{return dropped_;}uint64_t BoxesSent()const{return boxes_;}
 bool UsingH264()const{return h264_;}uint64_t H264Bytes()const{return h264Bytes_;}uint64_t H264Callbacks()const{return h264Count_;}
 static void OnImageFrame(E_DjiLiveViewCameraPosition,const uint8_t*,uint32_t,T_DjiLiveviewImageInfo);
 static void OnH264Frame(E_DjiLiveViewCameraPosition,const uint8_t*,uint32_t);
 private:
 struct Packet{std::vector<uint8_t>data;uint64_t stamp=0;};
 void WorkerLoop();void StopLocked();void Error(const std::string&);
 static std::atomic<VisionService*> instance_;
 std::unique_ptr<VisionDetectorBase>detector_;VisionConfig conf_;
 bool liveviewInitialized_=false;
 std::atomic<VisionState>state_{VisionState::UNINITIALIZED};
 E_DjiLiveViewCameraPosition pos_=DJI_LIVEVIEW_CAMERA_POSITION_NO_1;
 E_DjiLiveViewCameraSource source_=DJI_LIVEVIEW_CAMERA_SOURCE_DEFAULT;
 std::atomic<bool>run_{false},stream_{false},h264_{false},inference_{false};
 std::mutex stateMutex_,frameMutex_,callbackMutex_;mutable std::mutex errorMutex_;
 std::string error_;std::thread worker_;std::condition_variable frameCv_;
 std::vector<uint8_t>latest_;int width_=0,height_=0;uint32_t frame_=0;uint64_t stamp_=0;
 bool fresh_=false,resetDecoder_=false;std::deque<Packet>packets_;size_t queued_=0;
 VisionResultCallback result_,followResult_;VisionFrameCallback frameCallback_;
 std::atomic<uint64_t>received_{0},detected_{0},dropped_{0},boxes_{0},h264Bytes_{0},h264Count_{0};
};
} // namespace maicro
