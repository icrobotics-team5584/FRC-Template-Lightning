#include "devices/RobotControllerReport.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

namespace {

// Every field this report logs, with its name under the device's report/ folder. LogTo and
// ReplayFrom both go through these lists, so each name is written only here. runPerField is a
// function, called once per field with the field's name and the field.
void ForEachLogField(auto& report, auto runPerField) {
  runPerField("batteryVoltage", report.batteryVoltage);
  runPerField("isBrownedOut", report.isBrownedOut);
  runPerField("isSystemTimeValid", report.isSystemTimeValid);
}

void ForEachCANBusLogField(auto& bus, auto runPerField) {
  runPerField("statusCode", bus.statusCode);
  runPerField("busUtilization", bus.busUtilization);
  runPerField("state", bus.state);
  runPerField("receiveErrorCounter", bus.receiveErrorCounter);
  runPerField("transmitErrorCounter", bus.transmitErrorCounter);
  runPerField("busErrorCount", bus.busErrorCount);
  runPerField("arbitrationLostCount", bus.arbitrationLostCount);
  runPerField("restartCount", bus.restartCount);
  runPerField("busOffCount", bus.busOffCount);
  runPerField("txFullCount", bus.txFullCount);
}

}  // namespace

void RobotControllerReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachLogField(*this, [&](std::string_view name, const auto& value) { table.Log(name, value); });
  for (const CANBusReport& bus : canBuses) {
    wpi::telemetry::TelemetryTable& busTable = table.GetTable(bus.name);
    ForEachCANBusLogField(
      bus, [&](std::string_view name, const auto& value) { busTable.Log(name, value); });
  }
}

RobotControllerReport RobotControllerReport::ReplayFrom(
  std::string_view logPath, std::span<const ctre::phoenix6::CANBus> canBuses) {
  const std::string reportPath = std::string(logPath) + "/report";
  RobotControllerReport report;
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });
  for (const ctre::phoenix6::CANBus& canBus : canBuses) {
    CANBusReport& bus = report.canBuses.emplace_back();
    bus.name = canBus.GetName();
    const std::string busPath = reportPath + "/" + bus.name;
    ForEachCANBusLogField(
      bus, [&](std::string_view name, auto& value) { replay::ReadField(busPath, name, value); });
  }
  return report;
}

}  // namespace devices
