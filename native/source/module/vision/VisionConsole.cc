#include "vision/VisionConsole.h"
#include "vision/YoloTrtDetector.h"
#include "controller/SimulatorSession.h"
#include <iomanip>
#include <locale>
#include <sstream>

namespace maicro {
namespace {
std::string Json(const std::string &value) {
  std::string out="\"";
  for (unsigned char c:value) {
    if (c=='"'||c=='\\') {out+='\\';out+=c;}
    else if (c>=32) out+=c;
  }
  return out+'"';
}
std::string Result(const char *error=nullptr) {
  return error ? "{\"accepted\":false,\"reason\":"+Json(error)+"}\n" : "{\"accepted\":true}\n";
}
}
VisionConsole::VisionConsole(FlightController &flight,E_MaicroMountPosition camera):flight_(flight) {
  VisionConfig config;
  config.defaultCameraPosition=camera==MAICRO_MOUNT_POSITION_UNKNOWN ? DJI_LIVEVIEW_CAMERA_POSITION_FPV
      : static_cast<E_DjiLiveViewCameraPosition>(camera);
  config.enginePath="/home/dji/m3_follow_runtime/current/yolov5s.engine";
  config.labelsPath="/home/dji/m3_follow_runtime/current/coco.names";
  vision_.SetDetector(std::unique_ptr<VisionDetectorBase>(new YoloTrtDetector));
  vision_.Init(config);
  bridge_.Configure(&vision_,&flight_,[this](const std::string &line){
    const auto start=line.find("TRK,FOLLOW_EVT,");
    if (start==0) {
      const auto end=line.find(',',15);
      const auto phase=line.substr(15,end-15);
      {std::lock_guard<std::mutex> lock(eventMutex_);phase_=phase;}
      if(!stopped_ && (phase=="STOPPED"||phase=="target_lost"||phase=="link_lost"||phase=="authority"
          ||phase=="landed"||phase=="execution_mode_unavailable"||phase=="flight_mode"||phase=="telemetry"
          ||phase=="recon_not_found"||phase=="recon_detection_failed"||phase=="recon_heading_timeout"
          ||phase=="gimbal_telemetry"||phase=="gimbal_authority"||phase=="joystick"||phase=="mode")) {
        bridge_.Enable(false);
      }
    }
  },{});
}
VisionConsole::~VisionConsole() {Stop();}
void VisionConsole::Stop() {
  if (stopped_.exchange(true)) return;
  bridge_.Stop();vision_.Shutdown();
}
std::string VisionConsole::Status() {
  const auto frame=bridge_.Snapshot();
  const auto now=FollowNowMs();
  const bool requested=bridge_.DetectionRequested();
  const bool fresh=requested && frame.stamp && now>=frame.stamp && now-frame.stamp<=700;
  std::string phase;
  {std::lock_guard<std::mutex> lock(eventMutex_);phase=phase_;}
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(7);
  out<<"{\"supported\":true,\"detecting\":"<<(requested&&vision_.IsRunning()?"true":"false")
     <<",\"recognition_active\":"<<(requested?"true":"false")
     <<",\"camera_position\":"<<static_cast<int>(vision_.DefaultPosition())
     <<",\"camera_mode\":"<<Json(vision_.DefaultPosition()==DJI_LIVEVIEW_CAMERA_POSITION_FPV?"fpv":"gimbal")
     <<",\"angle_feedback_available\":"<<(flight_.Vehicle()->IsGimbalAvailable()?"true":"false")
     <<",\"tracking_mode\":"<<Json(flight_.Vehicle()->IsGimbalAvailable()?"gimbal":"fpv_body_heading")
     <<",\"execution_mode\":"<<Json(simulationMission_?"simulation":"flight")
     <<",\"inference_ready\":"<<(vision_.HasInference()?"true":"false")
     <<",\"active\":"<<(flight_.IsVisualFollowing()?"true":"false")
     <<",\"phase\":"<<Json(phase)<<",\"error\":"<<Json(vision_.LastError())
     <<",\"epoch\":\""<<bridge_.Epoch()<<"\",\"selected_id\":\""<<bridge_.Selected()
     <<"\",\"frame\":"<<frame.frame<<",\"frame_age_ms\":"<<(frame.stamp && now>=frame.stamp?now-frame.stamp:0)
     <<",\"fresh\":"<<(fresh?"true":"false")<<",\"width\":"<<frame.width
     <<",\"height\":"<<frame.height<<",\"frames_detected\":"<<vision_.FramesDetected()<<",\"targets\":[";
  bool comma=false;
  if (fresh) for (const auto &box:frame.boxes) {
    if (comma)out<<',';comma=true;
    out<<"{\"id\":\""<<box.id<<"\",\"x\":"<<box.x<<",\"y\":"<<box.y
       <<",\"w\":"<<box.w<<",\"h\":"<<box.h<<",\"confidence\":"<<box.confidence<<'}';
  }
  out<<"]}\n";return out.str();
}
std::string VisionConsole::Request(const std::string &request,bool readOnly) {
  if (request=="VISION_STATUS")return Status();
  if (readOnly)return Result("read_only");
  if (request=="VISION_STOP"||request=="VISION_SIM_STOP") {
    if(flight_.IsVisualFollowing()&&simulationMission_!=(request=="VISION_SIM_STOP"))return Result("execution_mode_mismatch");
    bridge_.Enable(false);return Result();
  }
  if (request=="VISION_PING"||request=="VISION_SIM_PING") {
    if(flight_.IsVisualFollowing()&&simulationMission_!=(request=="VISION_SIM_PING"))return Result("execution_mode_mismatch");
    flight_.KeepVisualFollowAlive();return Result();
  }
  if (request=="VISION_DETECT 1") {bridge_.Enable(true);return Result();}
  if (request=="VISION_DETECT 0") {bridge_.Enable(false);return Result();}
  std::istringstream input(request);input.imbue(std::locale::classic());
  std::string verb,extra;input>>verb;
  FollowSettings settings;
  const bool simulated=verb=="VISION_SIM_RECON"||verb=="VISION_SIM_START";
  std::string session;
  if (verb=="VISION_RECON"||verb=="VISION_SIM_RECON") {
    float heading;
    if (!(input>>heading>>settings.speed>>settings.heightFraction)
        ||(simulated&&(!(input>>session)||!SimulatorSessionId(session)))||(input>>extra)
        ||!std::isfinite(heading)||heading<0||heading>=360||!settings.Valid())return Result("follow_args");
    settings.executionGuard=VisualExecutionGuard(simulated,session);
    const char*error=bridge_.Recon(heading,settings);if(!error)simulationMission_=simulated;
    return Result(error);
  }
  if (verb=="VISION_START"||verb=="VISION_SIM_START") {
    uint64_t epoch,id;
    if (!(input>>epoch>>id>>settings.speed>>settings.heightFraction)
        ||(simulated&&(!(input>>session)||!SimulatorSessionId(session)))||(input>>extra)||!epoch||!id||!settings.Valid())return Result("follow_args");
    settings.executionGuard=VisualExecutionGuard(simulated,session);
    const char*error=bridge_.Start(epoch,id,settings);if(!error)simulationMission_=simulated;
    return Result(error);
  }
  return Result("unsupported_action");
}
}
