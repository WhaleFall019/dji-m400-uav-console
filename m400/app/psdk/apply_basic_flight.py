"""Add normal auto-takeoff with result tracking, using the existing DJI controller."""
from pathlib import Path
import sys
from apply_simulator import edit


def apply(root):
    header = 'module/controller/FlightController.h'
    source = 'module/controller/FlightController.cc'
    edit(root, header, '  SIMULATION_TAKEOFF,', '  SIMULATION_TAKEOFF,\n  BASIC_TAKEOFF,')
    edit(root, header, 'PostSimulationTakeoff();', 'PostSimulationTakeoff(bool simulated = true);')
    edit(root, header, 'ExecuteSimulationTakeoff();', 'ExecuteSimulationTakeoff(bool simulated = true);')
    edit(root, source, '  if (flightCmd == FlightCmd::SIMULATION_TAKEOFF) {',
         '  if (flightCmd == FlightCmd::BASIC_TAKEOFF) {\n'
         '    ExecuteSimulationTakeoff(false);\n    return;\n  }\n'
         '  if (flightCmd == FlightCmd::SIMULATION_TAKEOFF) {')
    edit(root, source, '    case FlightCmd::SIMULATION_TAKEOFF:',
         '    case FlightCmd::BASIC_TAKEOFF:\n      return "BASIC_TAKEOFF";\n'
         '    case FlightCmd::SIMULATION_TAKEOFF:')
    native = 'module/mop/SimulatorTakeoff.cc'
    edit(root, native, 'FlightController::PostSimulationTakeoff()',
         'FlightController::PostSimulationTakeoff(bool simulated)')
    edit(root, native, 'static_cast<int>(FlightCmd::SIMULATION_TAKEOFF), token',
         'static_cast<int>(simulated ? FlightCmd::SIMULATION_TAKEOFF : FlightCmd::BASIC_TAKEOFF), token')
    edit(root, native, 'FlightController::ExecuteSimulationTakeoff()',
         'FlightController::ExecuteSimulationTakeoff(bool simulated)')
    edit(root, native, 'if (!SimulatorOnGround() || !vehicle_->ReadVoiceFlightTelemetry(state) ||',
         'if ((simulated && !SimulatorOnGround()) || !vehicle_->ReadVoiceFlightTelemetry(state) ||')
    edit(root, 'module/mop/RosFlightBridge.cc', '  if (request == "SIMULATION_TAKEOFF") {',
         '''  if (request == "BASIC_TAKEOFF") {
    if (readOnly_) return Rejected("read_only");
    const auto id = flight_.PostSimulationTakeoff(false);
    if (!id) return Rejected("flight_controller_busy");
    return "{\\"queued\\":true,\\"request_id\\":" + std::to_string(id) + "}\\n";
  }
  if (request == "SIMULATION_TAKEOFF") {''')
    edit(root, 'module/mop/RosFlightBridge.cc', '  const bool pulse = request == "BENCH_PULSE";',
         '''  if (request == "PRIORITY_LAND") {
    if (readOnly_) return Rejected("read_only");
    if (!fresh) return Rejected("fresh_telemetry_unavailable");
    flight_.CancelRosFlightMonitor();
    flight_.PostCmd(FlightCmd::LANDING);
    return "{\\"queued\\":true}\\n";
  }
  const bool pulse = request == "BENCH_PULSE";''')
    edit(root, 'module/mop/RosFlightBridge.cc', '    if (fresh) {',
         '''    if (fresh) {
      float32_t height = 0;
      if (vehicle_.QueryDroneHeightFusion(height) == 0 && std::isfinite(height)) {
        out << ",\\"height_fusion_m\\":" << height;
      }''')


if __name__ == '__main__':
    apply(Path(sys.argv[1]))
