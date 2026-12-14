#include "controller/FlightController.h"
#include "vehicle/VehicleDjiPsdk.h"
#include "dji_error.h"
#include "vehicle/dji_psdk/JoystickWrite.h"
#include "hal/hal_usb_bulk.h"
#include "controller/SimulatorSession.h"
#include "mop/MotionTiming.h"
#include "vision/VisionConsole.h"
#include <cassert>
#include <iostream>
#include <thread>
#include <cstring>
#include "dji_fc_subscription.h"

extern "C" T_DjiReturnCode __wrap_DjiFcSubscription_GetLatestValueOfTopic(
    E_DjiFcSubscriptionTopic topic,uint8_t *data,uint16_t size,T_DjiDataTimestamp *timestamp) {
  if(topic!=DJI_FC_SUBSCRIPTION_TOPIC_GPS_DETAILS || size<sizeof(T_DjiFcSubscriptionGpsDetails))
    return static_cast<T_DjiReturnCode>(1);
  T_DjiFcSubscriptionGpsDetails gps{};gps.fixState=DJI_FC_SUBSCRIPTION_GPS_FIX_STATE_3D_FIX;
  std::memcpy(data,&gps,sizeof(gps));if(timestamp)*timestamp={};return 0;
}

using namespace maicro;
struct FakeVehicle : VehicleBase {
  std::atomic<int> state{MAICRO_FLIGHT_STATUS_IN_AIR},owner{4},loss{0};
  std::atomic<int> mode{MAICRO_DISPLAY_MODE_P_GPS};
  std::atomic<int> obtains{0},releases{0},feeds{0},takeoffs{0},landings{0};
  std::atomic<int> gimbalCalls{0};
  FakeVehicle(){gimbalAvailable_=true;}
  void UseFpv(){gimbalAvailable_=false;}
  int64_t InitVehicleObject(const ConfM3Gimbal*)override{return 0;}
  int64_t StartApplication()override{return 0;}
  void DeInitVehicleObject()override{}
  int64_t ResetGimbal(E_MaicroMountPosition)override{++gimbalCalls;return 0;}
  int64_t RotateGimbal(E_MaicroMountPosition,float,float,float,double,bool)override{++gimbalCalls;return 0;}
  int64_t SetGimbalMode(E_MaicroMountPosition,E_MaicroGimbalMode)override{++gimbalCalls;return 0;}
  bool IsFlightCtrlReady()override{return true;}
  int64_t StartFlightControl()override{++obtains;owner=4;return 0;}
  int64_t StopFlightControl()override{++releases;owner=0;mode=MAICRO_DISPLAY_MODE_P_GPS;return 0;}
  FlightControlOwner ControlOwnerSnapshot()const override{return static_cast<FlightControlOwner>(owner.load());}
  int64_t FlightControlTakeoff()override{++takeoffs;return 0;}
  int64_t FlightControlLanding()override{++landings;mode=MAICRO_DISPLAY_MODE_AUTO_LANDING;state=MAICRO_FLIGHT_STATUS_STOPED;return 0;}
  int64_t FlightControlStartGroundMotors()override{assert(false);return -1;}
  int64_t FlightControlStopGroundMotors()override{assert(false);return -1;}
  int64_t FlightControlConfirmLanding()override{return 0;}
  int64_t FlightControlGoHome()override{assert(false);return -1;}
  int64_t FlyToPosition(const S_MaicroPosition&,float,uint8_t)override{assert(false);return -1;}
  uint8_t QueryFlyToMissionState()override{return 0;}
  float QueryFlyToRemainDistance()override{return 0;}
  int64_t SetVelocityControlBody()override{return 0;}
  int64_t SetVelocityControlGround()override{return 0;}
  int64_t FeedVelocityVector(float x,float y,float z,float yaw)override{
    if(owner!=4)return -1;
    assert(std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z)&&std::isfinite(yaw));
    assert(std::hypot(x,y)<=2.01 && std::abs(z)<0.001);++feeds;return 0;
  }
  int64_t QueryDroneStatus(E_MaicroFlightStatus &out)override{out=static_cast<E_MaicroFlightStatus>(state.load());return 0;}
  int64_t QueryDroneDisplayMode(uint8_t &out)override{out=mode.load();return 0;}
  int64_t QueryDronePosition(S_MaicroPosition &out)override{out={118,32,10,18};return 0;}
  int64_t QueryDroneRelativeHeight(float &out)override{out=10;return 0;}
  int64_t QueryDroneHeightFusion(float &out)override{out=10;return 0;}
  int64_t QueryGimbalAngles(S_MaicroGimbalAngles &out)override{out={};return 0;}
  int64_t QueryTrackGimbalAngles(S_MaicroGimbalAngles &out)override{++gimbalCalls;out={};return 0;}
  int64_t QueryDroneYaw(float &out)override{out=0;return 0;}
  int64_t QueryRtkSolution(uint8_t &out)override{out=50;return 0;}
  bool ReadVoiceFlightTelemetry(VoiceFlightTelemetry &out)override{
    out={};out.status=static_cast<E_MaicroFlightStatus>(state.load());out.displayMode=mode.load();
    out.position={118,32,10,18};out.altitude=10;return true;
  }
  uint32_t VoiceControlLossCount()const override{return loss;}
};
struct MotionVehicle : FakeVehicle {
  std::mutex sampleMutex;
  double fused=100,north=0,east=0;
  int samples=0;bool horizontalNoise=true;
  double velocityX=0,velocityY=0,velocityZ=0;
  std::atomic<int> horizontalFeeds{0},verticalFeeds{0};
  bool ReadVoiceFlightTelemetry(VoiceFlightTelemetry &out)override {
    std::lock_guard<std::mutex> lock(sampleMutex);++samples;
    const double jitter=horizontalNoise?(samples%2?2.0:-2.0):0;
    out={};out.status=MAICRO_FLIGHT_STATUS_IN_AIR;out.displayMode=MAICRO_DISPLAY_MODE_P_GPS;
    out.position={118+(east+jitter)/94300.0,32+(north+jitter)/111319.49,
                  static_cast<float>(samples%2?120:80),18};
    out.altitude=fused;out.yawDeg=0;
    out.velocityValid=true;out.velocityNorth=velocityX;out.velocityEast=velocityY;out.velocityUp=velocityZ;
    out.velocityMonoNs=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    return true;
  }
  int64_t FeedVelocityVector(float x,float y,float z,float yaw)override {
    assert(owner==4 && std::hypot(x,y)<=2.001 && std::abs(z)<=1.001 && yaw==0);
    if(std::hypot(x,y)>.01)++horizontalFeeds;if(std::abs(z)>.01)++verticalFeeds;
    std::lock_guard<std::mutex> lock(sampleMutex);
    velocityX=x;velocityY=y;velocityZ=z;
    north+=x*.05;east+=y*.05;fused+=z*.05;++feeds;return 0;
  }
};
namespace {
bool shortWrite=false;
unsigned obtainCount = 0, releaseCount = 0, joystickCount = 0;
T_DjiReturnCode obtainResult = 0, releaseResult = 0;
}
extern "C" T_DjiReturnCode __wrap_DjiFlightController_ObtainJoystickCtrlAuthority() {
  ++obtainCount;
  return obtainResult;
}
extern "C" T_DjiReturnCode __wrap_DjiFlightController_ReleaseJoystickCtrlAuthority() {
  ++releaseCount;
  return releaseResult;
}
namespace maicro {
T_DjiReturnCode CheckedBulkWrite(T_DjiUsbBulkHandle, const uint8_t *, uint32_t, uint32_t *);
}
extern "C" T_DjiReturnCode __wrap_HalUsbBulk_WriteData(T_DjiUsbBulkHandle, const uint8_t *, uint32_t len, uint32_t *n) {
  if(!shortWrite)*n=len;
  return 0;  // reproduce the HAL error path that leaves *n untouched
}
extern "C" T_DjiReturnCode __wrap_DjiFlightController_ExecuteJoystickAction(T_DjiFlightControllerJoystickCommand) {
  ++joystickCount;
  uint8_t data[8]{};
  uint32_t written=sizeof(data);
  assert(JoystickWrite::Current());
  auto code=CheckedBulkWrite(nullptr,data,sizeof(data),&written);
  assert((code!=0)==shortWrite && written==(shortWrite?0:8));
  return 0;
}

struct StalledVehicle : FakeVehicle {
  int delayMs=0;
  bool takeover=false;
  std::atomic<int> nonzero{0};
  int64_t FeedVelocityVector(float x,float y,float z,float yaw) override {
    ++feeds;
    if(x || y || z || yaw) {
      ++nonzero;
      std::this_thread::sleep_for(std::chrono::milliseconds(delayMs));
      if(takeover){owner=0;++loss;}
    }
    return 0;
  }
};
struct InstantTakeoffVehicle : FakeVehicle {
  int64_t FlightControlTakeoff()override{++takeoffs;state=MAICRO_FLIGHT_STATUS_IN_AIR;return 0;}
};
bool Until(const std::function<bool()> &condition,int ms=1200) {
  const auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(ms);
  while(std::chrono::steady_clock::now()<end){if(condition())return true;std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  return condition();
}
void Update(VisualTrackStore &store,uint32_t id) {
  VisionFrameResult frame;frame.imageWidth=1000;frame.imageHeight=1000;frame.frameId=id;
  VisionDetection p;p.classId=0;p.cx=p.cy=500;p.width=100;p.height=200;p.confidence=.9;
  frame.detections.push_back(p);store.Update(frame,FollowNowMs());
}
int main() {
  {
    VehicleDjiPsdk sdk;
    assert(sdk.StartFlightControl()==0);
    releaseResult=DJI_ERROR_SYSTEM_MODULE_CODE_TIMEOUT;
    assert(sdk.StopFlightControl()==0xe1 && sdk.LastFlightControlError()==0xe1);
    assert(sdk.UplinkBlocked());
    for(int i=0;i<6;++i) assert(sdk.StartFlightControl()!=0);
    assert(obtainCount==1 && releaseCount==1);
    assert(sdk.FeedVelocityVector(1,0,0,0)!=0 && joystickCount==0);
    assert(sdk.FeedVelocityVector(0,0,0,0)==0 && joystickCount==1);
  }
  {
    VehicleDjiPsdk sdk;
    obtainResult=DJI_ERROR_SYSTEM_MODULE_CODE_TIMEOUT;
    assert(sdk.StartFlightControl()==0xe1 && sdk.UplinkBlocked());
    assert(sdk.StartFlightControl()!=0 && obtainCount==2);
  }
  {
    VehicleDjiPsdk sdk;
    shortWrite=true;
    assert(sdk.FeedVelocityVector(1,0,0,0)!=0 && sdk.UplinkBlocked());
    shortWrite=false;
  }
  for(int delay : {521,450,410}) {
    StalledVehicle vehicle;vehicle.delayMs=delay;vehicle.takeover=delay==410;
    FlightController flight;S_FlightConf conf{};flight.Init(&vehicle,conf);
    const std::string id(32,'c');
    auto &motion=flight.Motion();
    assert(motion.Request(flight,vehicle,"MOTION "+id+" move 2 0 0").find("queued")!=std::string::npos);
    assert(Until([&]{
      return motion.Request(flight,vehicle,"MOTION_STATUS "+id).find("joystick_send_stalled")!=std::string::npos;
    },2000));
    assert(vehicle.nonzero==1 && vehicle.feeds==(vehicle.takeover?1:2));
    assert(vehicle.releases==(vehicle.takeover?0:1));
    flight.DeInit();
  }
  std::cout<<"PASS 521/346ms stalls, takeover, release and obtain E1, six suppressed reacquisitions"<<std::endl;
  MotionObservation onset;
  assert(onset.Update(.1,1000000000,.2)==0);
  assert(onset.Update(.4,1100000000,.2)==0);
  assert(onset.Update(.4,1100000000,.2)==0); // repeated sample is not sustained motion
  assert(onset.Update(.1,1200000000,.2)==0);
  assert(onset.Update(.4,1300000000,.2)==0);
  assert(onset.Update(.4,1450000000,.2)==1300000000);
  {
    InstantTakeoffVehicle takingOff;takingOff.state=MAICRO_FLIGHT_STATUS_STOPED;
    FlightController executor;S_FlightConf conf{};executor.Init(&takingOff,conf);
    const auto request=executor.PostSimulationTakeoff(false);assert(request);
    std::string status;
    assert(Until([&]{status=executor.SimulationTakeoffStatus(request);return status.find("\"phase\":\"succeeded\"")!=std::string::npos;},4500));
    for(const char *field:{"queued_mono_ns","worker_mono_ns","authority_mono_ns","first_command_mono_ns","first_motion_mono_ns"}) {
      assert(status.find(std::string("\"")+field+"\":")!=std::string::npos);
      assert(status.find(std::string("\"")+field+"\":0")==std::string::npos);
    }
    assert(takingOff.takeoffs==1);executor.DeInit();
  }
  auto far=FixedMotionVelocity(3,4,2),near=FixedMotionVelocity(.36,0,-.26);
  assert(std::abs(std::hypot(far.x,far.y)-2)<1e-5 && far.z==1);
  assert(near.x==2 && near.y==0 && near.z==-1);
  auto arrived=FixedMotionVelocity(.2,.2,.2);
  assert(arrived.x==0 && arrived.y==0 && arrived.z==0);
  // The actual motion executor must finish a vertical goal despite drifting
  // GPS XY/ellipsoid altitude. Only fused altitude changes with the vehicle.
  for(bool vertical:{true,false}) {
    MotionVehicle moving;moving.horizontalNoise=vertical;
    FlightController executor;S_FlightConf movementConf{};executor.Init(&moving,movementConf);
    const std::string id(32,vertical?'a':'b');
    auto reply=executor.Motion().Request(executor,moving,"MOTION "+id+(vertical?" move 0 0 2":" move 2 0 0"));
    assert(reply.find("\"accepted\":true")!=std::string::npos);
    assert(Until([&]{
      reply=executor.Motion().Request(executor,moving,"MOTION_STATUS "+id);
      return reply.find("\"phase\":\"succeeded\"")!=std::string::npos;
    },4500));
    assert(reply.find("\"altitude_source\":\"altitude_fused\"")!=std::string::npos);
    assert(reply.find("\"first_command_mono_ns\":0")==std::string::npos);
    assert(reply.find("\"first_motion_mono_ns\":0")==std::string::npos);
    assert(reply.find("\"first_command_mono_ns\":")!=std::string::npos);
    assert(reply.find("\"first_motion_mono_ns\":")!=std::string::npos);
    if(vertical) {assert(moving.horizontalFeeds==0 && moving.verticalFeeds>0);assert(std::abs(moving.fused-102)<=.251);}
    else {assert(moving.horizontalFeeds>0 && moving.verticalFeeds==0);}
    assert(moving.takeoffs==0 && moving.releases==1);executor.DeInit();
  }
  FakeVehicle vehicle;FlightController flight;S_FlightConf conf{};
  flight.Init(&vehicle,conf);VisualTrackStore store;store.Reset(100);flight.SetVisualTracker(&store);Update(store,1);
  FollowSettings settings;settings.speed=.5;
  vehicle.state=MAICRO_FLIGHT_STATUS_STOPED;
  assert(std::string(flight.RequestVisualFollow(100,1,settings))=="notinair");
  assert(vehicle.obtains==0&&vehicle.takeoffs==0);
  vehicle.state=MAICRO_FLIGHT_STATUS_IN_AIR;
  assert(flight.RequestVisualFollow(100,1,settings)==nullptr);
  assert(Until([&]{return vehicle.feeds>0;}));
  assert(!flight.PostRosCommand(FlightCmd::ROS_MOTION));
  flight.RequestVisualFollowStop();assert(Until([&]{return !flight.IsVisualFollowing();}));
  assert(vehicle.releases==1&&vehicle.owner==0&&vehicle.takeoffs==0);

  Update(store,2);assert(flight.RequestVisualFollow(100,1,settings)==nullptr);
  assert(Until([&]{return vehicle.obtains==2&&vehicle.feeds>1;}));
  const auto releases=vehicle.releases.load();vehicle.owner=0;++vehicle.loss;
  assert(Until([&]{return !flight.IsVisualFollowing();}));
  assert(vehicle.releases==releases&&vehicle.obtains==2);

  Update(store,3);assert(flight.RequestVisualFollow(100,1,settings)==nullptr);
  assert(Until([&]{return vehicle.obtains==3;}));
  flight.PostCmd(FlightCmd::LANDING);flight.RequestVisualFollowStop();
  assert(Until([&]{return vehicle.landings==1;}));
  assert(Until([&]{return vehicle.owner==0;}));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  assert(vehicle.takeoffs==0);

  vehicle.state=MAICRO_FLIGHT_STATUS_IN_AIR;Update(store,4);
  assert(flight.RequestVisualFollow(100,1,settings)==nullptr);
  // Keep the visual target fresh, but deliberately omit operator heartbeats.
  const auto end=FollowNowMs()+4300;uint32_t frame=5;
  while(FollowNowMs()<end && flight.IsVisualFollowing()){
    Update(store,frame++);std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  assert(!flight.IsVisualFollowing()&&vehicle.owner==0&&vehicle.takeoffs==0);
  vehicle.UseFpv();Update(store,frame++);
  const auto gimbalBefore=vehicle.gimbalCalls.load();
  assert(flight.RequestVisualFollow(100,1,settings)==nullptr);
  assert(Until([&]{return vehicle.owner==4;}));
  flight.RequestVisualFollowStop();assert(Until([&]{return !flight.IsVisualFollowing();}));
  assert(vehicle.gimbalCalls==gimbalBefore);
  std::atomic<bool> reconLocked{false};
  flight.SetFollowEvents([&](const std::string &e){if(e.find("RECON_LOCKED")!=std::string::npos)reconLocked=true;});
  ReconRequest recon;recon.heading=0;recon.beginDetection=[]{};recon.detectionState=[]{return 1;};
  assert(flight.RequestVisualRecon(recon,settings)==nullptr);
  const auto reconDeadline=FollowNowMs()+2000;
  while(!reconLocked && FollowNowMs()<reconDeadline){
    Update(store,frame++);flight.KeepVisualFollowAlive();std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  assert(reconLocked);flight.RequestVisualFollowStop();assert(Until([&]{return !flight.IsVisualFollowing();}));
  assert(vehicle.gimbalCalls==gimbalBefore&&vehicle.takeoffs==0);
  flight.DeInit();

  ReconSweep sweep(0);assert(sweep.Heading(9999,0)==0);assert(sweep.Heading(10000,0)==30);
  assert(sweep.Heading(10100,30)==30);assert(sweep.Heading(10400,30)==-30);
  ReconTargetSelector selector;VisualSnapshot snap;snap.epoch=1;snap.width=snap.height=1000;
  VisualBox box;box.id=7;box.klass=0;box.x=box.y=.5;box.w=.1;box.h=.2;box.confidence=.9;snap.boxes={box};
  snap.stamp=1000;assert(selector.Update(snap,1000)==0);
  snap.stamp=1300;assert(selector.Update(snap,1300)==0);
  snap.stamp=1600;assert(selector.Update(snap,1600)==7);
  assert(selector.Update(snap,1600)==0);
  VisualBox person;person.seen=1000;person.x=person.y=.5f;person.w=.1f;person.h=.15f;
  auto fpv=FpvFollowControl(person,1000,settings,90);
  assert(std::abs(fpv.velocity.x)<1e-5 && fpv.velocity.y>0 && fpv.velocity.z==0);
  person.x=.8f;fpv=FpvFollowControl(person,1000,settings,0);
  assert(fpv.hold&&fpv.velocity.x==0&&fpv.velocity.y==0&&fpv.velocity.yaw>0);
  person.x=.5f;person.y=.9f;fpv=FpvFollowControl(person,1000,settings,0);assert(fpv.hold);
  person.y=.5f;fpv=FpvFollowControl(person,1400,settings,0);assert(fpv.hold&&!fpv.coast&&fpv.velocity.x==0);
  assert(FpvFollowControl(person,4100,settings,0).expired);
  const std::string sim="{\"ready\":true,\"aircraft\":\"pm440\",\"session_id\":\"unit-sim1\",\"age_ms\":12,\"state\":{\"flying\":true}}";
  assert(SimulatorSnapshotMatches(sim,"unit-sim1",true));
  assert(!SimulatorSnapshotMatches(sim,"other-session",true));
  assert(!SimulatorSnapshotMatches("{\"ready\":true,\"aircraft\":\"pm440\",\"age_ms\":500,\"flying\":true}","",true));
  assert(!SimulatorSnapshotMatches("{\"ready\":true,\"aircraft\":\"pm440\",\"age_ms\":10,\"flying\":false}","",true));
  {
    FakeVehicle standby;standby.UseFpv();FlightController idle;idle.Init(&standby,conf);
    VisionConsole console(idle,MAICRO_MOUNT_POSITION_UNKNOWN);
    const auto status=console.Request("VISION_STATUS",false);
    assert(status.find("\"recognition_active\":false")!=std::string::npos && status.find("\"targets\":[]")!=std::string::npos);
    assert(standby.obtains==0&&standby.feeds==0);
    console.Stop();idle.DeInit();
  }
  {
    FakeVehicle guarded;guarded.UseFpv();FlightController gated;gated.Init(&guarded,conf);
    VisualTrackStore targets;targets.Reset(200);Update(targets,1);gated.SetVisualTracker(&targets);
    std::atomic<bool> allowed{false};auto guardedSettings=settings;
    guardedSettings.executionGuard=[&]{return allowed.load();};
    assert(std::string(gated.RequestVisualFollow(200,1,guardedSettings))=="execution_mode_unavailable");
    assert(guarded.obtains==0);
    allowed=true;assert(gated.RequestVisualFollow(200,1,guardedSettings)==nullptr);
    assert(Until([&]{return guarded.feeds>0;}));
    allowed=false;assert(Until([&]{return !gated.IsVisualFollowing();}));
    assert(guarded.releases==1&&guarded.takeoffs==0);gated.DeInit();
  }
  std::cout<<"VISUAL_TESTS_PASS: ground guard, shared worker, stop, manual takeover, landing preemption, heartbeat expiry, recon sweep, stable identity\n";
}
