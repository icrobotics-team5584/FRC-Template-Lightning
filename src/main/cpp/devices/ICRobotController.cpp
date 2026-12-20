#include "devices/ICRobotController.h"

#include <wpi/system/RobotController.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

ICRobotController::ICRobotController(
  std::string_view logPath, std::initializer_list<wpi::CANPort> canPorts)
  : Device(logPath, "RobotController"), _canBuses(canPorts.begin(), canPorts.end()) {
  FillFirstReport();
}

wpi::units::volt_t ICRobotController::GetBatteryVoltage() const {
  return _report.batteryVoltage;
}
bool ICRobotController::IsBrownedOut() const {
  return _report.isBrownedOut;
}
const RobotControllerReport& ICRobotController::GetReport() const {
  return _report;
}

void ICRobotController::UpdateReport() {
  _report = RobotControllerReport{
    .batteryVoltage = wpi::RobotController::GetBatteryVoltage(),
    .isBrownedOut = wpi::RobotController::IsBrownedOut(),
    .isSystemTimeValid = wpi::RobotController::IsSystemTimeValid(),
  };

  // This asks Phoenix, because WPILib's GetCANStatus throws on a real SystemCore in alpha-7.
  for (const ctre::phoenix6::CANBus& canBus : _canBuses) {
    const ctre::phoenix6::CANBusStatus status = canBus.GetStatus();
    _report.canBuses.push_back(CANBusReport{
      .name = std::string(canBus.GetName()),
      .statusCode = static_cast<int>(status.Status),
      .busUtilization = status.BusUtilization.value(),
      .state = status.State.value,
      .receiveErrorCounter = status.REC,
      .transmitErrorCounter = status.TEC,
      .busErrorCount = static_cast<int>(status.BusErrorCount),
      .arbitrationLostCount = static_cast<int>(status.ArbitrationLostCount),
      .restartCount = static_cast<int>(status.RestartCount),
      .busOffCount = static_cast<int>(status.BusOffCount),
      .txFullCount = static_cast<int>(status.TxFullCount),
    });
  }
}

void ICRobotController::ReplayReport() {
  _report = RobotControllerReport::ReplayFrom(_logPath, _canBuses);
}

void ICRobotController::UpdateLogs() {
  _telemetryTable.Log("report", _report);
}

}  // namespace devices
