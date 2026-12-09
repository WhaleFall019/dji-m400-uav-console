"""Add simulator takeoff result tracking to a checkout with the shared ROS bridge."""
from pathlib import Path
import shutil
import sys


def edit(root, name, before, after):
    path = root / name
    text = path.read_text()
    if text.count(before) != 1:
        raise ValueError(f'Unexpected native source in {name}')
    path.write_text(text.replace(before, after, 1))


def apply(root):
    edit(root, 'module/controller/FlightController.h', '  ROS_MOTION,\n};',
         '  ROS_MOTION,\n  SIMULATION_TAKEOFF,\n};')
    edit(root, 'module/controller/FlightController.h', '  bool PostRosCommand(FlightCmd cmd);',
         '  bool PostRosCommand(FlightCmd cmd);\n  uint64_t PostSimulationTakeoff();\n'
         '  std::string SimulationTakeoffStatus(uint64_t generation);')
    edit(root, 'module/controller/FlightController.h', '  RosMotion motion_;',
         '  RosMotion motion_;\n  void ExecuteSimulationTakeoff();\n'
         '  std::mutex simulationMutex_;\n  uint64_t simulationGeneration_ = 0;\n'
         '  std::string simulationPhase_ = "idle";\n  uint64_t simulationCode_ = 0;\n'
         '  std::string simulationReason_ = "idle";')
    edit(root, 'module/controller/FlightController.cc', '  rosFlightInterrupted_ = false;',
         '  rosFlightInterrupted_ = false;\n  if (flightCmd == FlightCmd::SIMULATION_TAKEOFF) {\n'
         '    ExecuteSimulationTakeoff();\n    return;\n  }')
    edit(root, 'module/controller/FlightController.cc',
         '    case FlightCmd::ROS_MOTION:\n      return "ROS_MOTION";',
         '    case FlightCmd::ROS_MOTION:\n      return "ROS_MOTION";\n'
         '    case FlightCmd::SIMULATION_TAKEOFF:\n      return "SIMULATION_TAKEOFF";')
    edit(root, 'module/vehicle/VehicleBase.h', '  virtual int64_t FlightControlLanding(void) = 0;',
         '  virtual int64_t FlightControlLanding(void) = 0;\n'
         '  virtual uint64_t LastFlightControlError() const { return 0; }')
    edit(root, 'module/vehicle/VehicleDjiPsdk.h', '  int64_t FlightControlLanding(void);',
         '  int64_t FlightControlLanding(void);\n'
         '  uint64_t LastFlightControlError() const override { return lastFlightControlError_; }\n'
         '  std::atomic<uint64_t> lastFlightControlError_{0};')
    path = root / 'module/vehicle/VehicleDjiPsdk.cc'
    text = path.read_text()
    for name in ('StartFlightControl', 'FlightControlTakeoff'):
        marker = f'int64_t VehicleDjiPsdk::{name}(void) {{'
        start = text.index(marker)
        end = text.index('\n}', start) + 2
        function = text[start:end]
        function = function.replace('  if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {',
                                    '  lastFlightControlError_ = returnCode;\n'
                                    '  if (returnCode != DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS) {', 1)
        text = text[:start] + function + text[end:]
    path.write_text(text)
    edit(root, 'module/mop/RosFlightBridge.cc',
         '  if (request.compare(0, 6, "MOTION") == 0) {',
         '''  if (request == "SIMULATION_TAKEOFF") {
    if (readOnly_) return Rejected("read_only");
    const auto id = flight_.PostSimulationTakeoff();
    if (!id) return Rejected("flight_controller_busy");
    return "{\\"queued\\":true,\\"request_id\\":" + std::to_string(id) + "}\\n";
  }
  if (request.compare(0, 26, "SIMULATION_TAKEOFF_STATUS ") == 0) {
    std::istringstream input(request.substr(26));
    uint64_t id;
    std::string extra;
    if (!(input >> id) || (input >> extra)) return Rejected("invalid_request");
    return flight_.SimulationTakeoffStatus(id);
  }
  if (request.compare(0, 6, "MOTION") == 0) {''')
    shutil.copy2(Path(__file__).with_name('SimulatorTakeoff.cc'), root / 'module/mop/SimulatorTakeoff.cc')


if __name__ == '__main__':
    apply(Path(sys.argv[1]))
