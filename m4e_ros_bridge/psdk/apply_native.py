#!/usr/bin/env python3
"""Apply the bridge to a checkout of the existing m3_widget_gimbal project."""

import argparse
from pathlib import Path
import shutil


def replace_once(source, before, after):
    if source.count(before) != 1:
        raise ValueError(f"源码与桥接补丁不匹配。待匹配代码为 {before!r}")
    return source.replace(before, after, 1)


def apply_bridge(root, shared=False):
    changes = {
        "app/m3_widget_gimbal.cc": [
            ("#include <condition_variable>", "#include <condition_variable>\n#include <cstdlib>"),
            ("  maicro::upgrade::ApplyPendingAndExec(argc, argv);", """  const char *bridgeSocket = std::getenv("M4E_ROS_BRIDGE_SOCKET");
  if (!bridgeSocket || !*bridgeSocket) {
    maicro::upgrade::ApplyPendingAndExec(argc, argv);
  }"""),
        ],
        "module/controller/FlightController.h": [
            ('#include "TrackStore.h"', '#include "TrackStore.h"\n#include "mop/RosMotion.h"'),
            ("  VOICE_DEPART,\n};", "  VOICE_DEPART,\n  BENCH_MOTOR_PULSE,\n  BENCH_MOTOR_START,\n  ROS_GO_HOME,\n  ROS_MOTION,\n};"),
            ("enum class VoiceFlightStage", """enum class BenchPulseState {
  IDLE, QUEUED, STARTING, TIMING, STOPPING, STOPPED, START_UNKNOWN,
  STOP_UNKNOWN, AIRBORNE, REJECTED, RC_NOT_P_MODE, AUTHORITY_REJECTED,
  RUNNING, TIMEOUT_STOPPED, CANCELLED,
};

enum class VoiceFlightStage"""),
            ("  void PostCmd(FlightCmd cmd);", """  void PostCmd(FlightCmd cmd);
  bool PostRosCommand(FlightCmd cmd);
  RosMotion &Motion() { return motion_; }
  bool RequestBenchMotorStop();
  void CancelRosFlightMonitor() { rosFlightInterrupted_ = true; }
  const char *GetBenchPulseState() const;"""),
            ("  E_MaicroFlightStatus GetStatus(void);", """  void ExecuteBenchMotorPulse(bool voice);
  std::atomic<BenchPulseState> benchPulse_{BenchPulseState::IDLE};
  std::atomic<bool> benchStopRequested_{false};
  std::atomic<bool> rosFlightInterrupted_{false};
  RosMotion motion_;
  E_MaicroFlightStatus GetStatus(void);"""),
        ],
        "module/controller/FlightController.cc": [
            ('      return "VOICE_DEPART";\n    default:', '''      return "VOICE_DEPART";
    case FlightCmd::BENCH_MOTOR_PULSE:
      return "BENCH_MOTOR_PULSE";
    case FlightCmd::BENCH_MOTOR_START:
      return "BENCH_MOTOR_START";
    case FlightCmd::ROS_GO_HOME:
      return "ROS_GO_HOME";
    case FlightCmd::ROS_MOTION:
      return "ROS_MOTION";
    default:'''),
            ("void FlightController::Execute(int cmd) {", """bool FlightController::PostRosCommand(FlightCmd cmd) {
  if (cmd != FlightCmd::TAKEOFF && cmd != FlightCmd::LANDING &&
      cmd != FlightCmd::BENCH_MOTOR_PULSE && cmd != FlightCmd::BENCH_MOTOR_START &&
      cmd != FlightCmd::ROS_GO_HOME && cmd != FlightCmd::ROS_MOTION) return false;
  std::lock_guard<std::mutex> lock(voiceMutex_);
  const auto stage = voiceStatus_.stage;
  if (stage != VoiceFlightStage::IDLE && stage != VoiceFlightStage::COMPLETE &&
      stage != VoiceFlightStage::FAILED) return false;
  const auto generation = voiceGeneration_ + 1;
  if (!worker_.PostIfIdle(static_cast<int>(cmd), generation)) return false;
  voiceGeneration_ = generation;
  if (cmd == FlightCmd::BENCH_MOTOR_PULSE || cmd == FlightCmd::BENCH_MOTOR_START) {
    benchStopRequested_ = false;
    benchPulse_ = BenchPulseState::QUEUED;
  }
  return true;
}

void FlightController::Execute(int cmd) {"""),
            ("  const auto flightCmd = static_cast<FlightCmd>(cmd);", """  const auto flightCmd = static_cast<FlightCmd>(cmd);
  rosFlightInterrupted_ = false;
  if (flightCmd == FlightCmd::ROS_MOTION) {
    motion_.Run(*vehicle_, worker_);
    return;
  }
  if (flightCmd == FlightCmd::ROS_GO_HOME) {
    DoGoHomeNative();
    return;
  }
  if (flightCmd == FlightCmd::BENCH_MOTOR_PULSE || flightCmd == FlightCmd::BENCH_MOTOR_START) {
    ExecuteBenchMotorPulse(flightCmd == FlightCmd::BENCH_MOTOR_START);
    return;
  }"""),
            ('    if (!worker_.SleepMs(1000)) {\n      MAICRO_WARN("native go home monitor interrupted by new cmd");',
             '    if (rosFlightInterrupted_ || !worker_.SleepMs(1000)) {\n      MAICRO_WARN("native go home monitor interrupted");'),
            ('    if (!worker_.SleepMs(1000)) {\n      MAICRO_WARN("landing monitor interrupted by new cmd");',
             '    if (rosFlightInterrupted_ || !worker_.SleepMs(1000)) {\n      MAICRO_WARN("landing monitor interrupted");'),
            ('  if (!WaitLanded(300)) return false;\n  vehicle_->StopFlightControl();\n  Notify("降落完成");',
             '  const bool landed = WaitLanded(300);\n  vehicle_->StopFlightControl();\n'
             '  if (!landed) return false;\n  Notify("降落完成");'),
        ],
        "module/vehicle/VehicleBase.h": [
            ("  virtual int64_t FlightControlLanding(void) = 0;", """  virtual int64_t FlightControlLanding(void) = 0;
  virtual int64_t FlightControlStartGroundMotors() = 0;
  virtual int64_t FlightControlStopGroundMotors() = 0;"""),
        ],
        "module/vehicle/VehicleDjiPsdk.h": [
            ("  int64_t FlightControlLanding(void);", """  int64_t FlightControlLanding(void);
  int64_t FlightControlStartGroundMotors() override;
  int64_t FlightControlStopGroundMotors() override;"""),
        ],
        "module/vehicle/VehicleDjiPsdk.cc": [
            ('''    MAICRO_ERROR("Obtain joystick authority failed, error code: 0x%08llX",
                 returnCode);
    return -1;''', '''    MAICRO_ERROR("Obtain joystick authority failed, error code: 0x%08llX",
                 returnCode);
    return static_cast<int64_t>(returnCode);'''),
            ("int64_t VehicleDjiPsdk::FlightControlLanding(void) {", """int64_t VehicleDjiPsdk::FlightControlStartGroundMotors() {
  const auto result = DjiFlightController_TurnOnMotors();
  if (result == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) return 0;
  MAICRO_ERROR("PSDK ground motor start failed, code: 0x%08llX", result);
  return -1;
}

int64_t VehicleDjiPsdk::FlightControlStopGroundMotors() {
  const auto result = DjiFlightController_TurnOffMotors();
  if (result == DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) return 0;
  MAICRO_ERROR("PSDK ground motor stop failed, code: 0x%08llX", result);
  return -1;
}

int64_t VehicleDjiPsdk::FlightControlLanding(void) {"""),
        ],
        "module/pipeline/Pipeline_M3Gimbal.h": [
            ("namespace maicro {\nclass PipelineM3Gimbal", "namespace maicro {\nclass RosFlightBridge;\n\nclass PipelineM3Gimbal"),
            ("  MopCommandServer *mopCmd_ = nullptr;", "  MopCommandServer *mopCmd_ = nullptr;\n  RosFlightBridge *rosBridge_ = nullptr;"),
        ],
        "module/pipeline/Pipeline_M3Gimbal.cc": [
            ('#include "MaicroLogger.inl"', '#include <cstdlib>\n\n#include "MaicroLogger.inl"\n#include "mop/RosFlightBridge.h"'),
            ("int64_t PipelineM3Gimbal::Init(void) {", """int64_t PipelineM3Gimbal::Init(void) {
  const char *socketPath = std::getenv("M4E_ROS_BRIDGE_SOCKET");
  const bool bridgeMode = socketPath && *socketPath;"""),
            ("  if (InitGimbal()) {", "  if (!bridgeMode && InitGimbal()) {"),
            ("  if (InitWidget()) {", "  if (!bridgeMode && InitWidget()) {"),
            ("  // 初始化 MOP 命令服务端", """  if (bridgeMode) {
    const char *mode = std::getenv("M4E_ROS_BRIDGE_READ_ONLY");
    rosBridge_ = new RosFlightBridge(*flight_, *vehicle_, mode && std::string(mode) == "1");
    if (!rosBridge_->Start(socketPath)) {
      MAICRO_ERROR("start local ROS flight bridge failed at %s", socketPath);
      delete rosBridge_;
      rosBridge_ = nullptr;
      return -7;
    }
    return 0;
  }
  // 初始化 MOP 命令服务端"""),
            ("void PipelineM3Gimbal::DeInit(void) {", """void PipelineM3Gimbal::DeInit(void) {
  delete rosBridge_;
  rosBridge_ = nullptr;"""),
        ],
    }
    if shared:
        del changes["app/m3_widget_gimbal.cc"]
        changes["module/pipeline/Pipeline_M3Gimbal.cc"] = [
            ('#include "MaicroLogger.inl"', '#include <cstdlib>\n\n#include "MaicroLogger.inl"\n#include "mop/RosFlightBridge.h"'),
            ('  MAICRO_INFO(\n      "pipeline init ok, waiting for Pilot widget input / MOP commands");', """  const char *socketPath = std::getenv("M4E_ROS_BRIDGE_SOCKET");
  if (socketPath && *socketPath) {
    const char *mode = std::getenv("M4E_ROS_BRIDGE_READ_ONLY");
    const char *allowRoot = std::getenv("M4E_ROS_BRIDGE_ALLOW_ROOT");
    rosBridge_ = new RosFlightBridge(*flight_, *vehicle_, mode && std::string(mode) == "1",
                                     allowRoot && std::string(allowRoot) == "1");
    if (!rosBridge_->Start(socketPath)) {
      MAICRO_ERROR("start local ROS flight bridge failed at %s", socketPath);
      delete rosBridge_;
      rosBridge_ = nullptr;
    }
  }

  MAICRO_INFO(
      "pipeline init ok, waiting for Pilot widget input / MOP commands");"""),
            ("void PipelineM3Gimbal::DeInit(void) {", """void PipelineM3Gimbal::DeInit(void) {
  delete rosBridge_;
  rosBridge_ = nullptr;"""),
        ]
        changes["module/controller/FlightController.cc"].append(
            ("  int oldCmd = worker_.Post((int)cmd, voiceGeneration_);", """  if (benchPulse_ == BenchPulseState::QUEUED) {
    benchPulse_ = BenchPulseState::CANCELLED;
  }
  int oldCmd = worker_.Post((int)cmd, voiceGeneration_);""")
        )
        changes["module/controller/VoiceFlight.cc"] = [
            ("    worker_.Post(static_cast<int>(cmd), generation);", """    if (benchPulse_ == BenchPulseState::QUEUED) {
      benchPulse_ = BenchPulseState::CANCELLED;
    }
    worker_.Post(static_cast<int>(cmd), generation);""")
        ]
    updates = {}
    for relative, edits in changes.items():
        path = root / relative
        source = path.read_text(encoding="utf-8")
        for before, after in edits:
            source = replace_once(source, before, after)
        updates[path] = source
    bridge_dir = Path(__file__).resolve().parent
    sources = ("RosFlightBridge.h", "RosFlightBridge.cc", "BenchMotorPulse.cc",
               "RosBridgeSocket.h", "RosPsdkData.h", "RosPsdkData.cc", "RosMotion.h", "RosMotion.cc")
    for name in sources:
        destination = root / "module" / "mop" / name
        if destination.exists():
            raise ValueError(f"目标已包含 {name}，请从原有源码副本应用补丁。")
    for path, source in updates.items():
        path.write_text(source, encoding="utf-8")
    for name in sources:
        shutil.copyfile(bridge_dir / name, root / "module" / "mop" / name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--shared", action="store_true", help="Keep the original Pilot widgets and MOP server active.")
    args = parser.parse_args()
    try:
        apply_bridge(args.source, shared=args.shared)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
