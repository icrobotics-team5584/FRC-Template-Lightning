// The values the robot controller reports about itself every loop. A device reads hardware into
// one of these once each loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/voltage.hpp>

#include <ctre/phoenix6/CANBus.hpp>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace wpi::telemetry {
class TelemetryTable;
}

namespace devices {

// The health of one whole CAN bus, including traffic from devices that aren't made by CTRE.
// Every field reads 0 in sim, because Phoenix reports a sim bus as idle.
struct CANBusReport {
  // The bus name, eg "can_s0". It names this bus's folder in the log, and isn't a logged field.
  std::string name;

  // The Phoenix status code of this reading. Anything other than 0 means the other fields are not
  // real readings.
  int statusCode{0};
  // How busy the bus is, from 0 to 1. Above 0.9, devices may start to misbehave.
  double busUtilization{0};
  // The CAN controller's state, as a ctre::phoenix6::CANState value. 0 is normal operation.
  int state{0};
  // The controller's live error counters. These go up on errors and down on good traffic.
  int receiveErrorCounter{0};
  int transmitErrorCounter{0};
  // Running totals of problems seen on this bus.
  int busErrorCount{0};
  int arbitrationLostCount{0};
  int restartCount{0};
  int busOffCount{0};
  int txFullCount{0};
};

struct RobotControllerReport {
  // WPILib's GetCPUTemp throws on a real SystemCore in alpha-7, so CPU temperature isn't logged.
  // Add it here once allwpilib#9563 is released.

  // This is also what WPILib's GetInputVoltage returns, because both make the same HAL call.
  wpi::units::volt_t batteryVoltage{0};
  // Always false in sim, because WPILib's sim hard-codes it and has no setter.
  bool isBrownedOut{false};
  // Whether the robot clock has real time yet. Always true in sim.
  bool isSystemTimeValid{false};
  // One entry per CAN bus that the device was built with, in the same order.
  std::vector<CANBusReport> canBuses;

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static RobotControllerReport ReplayFrom(
    std::string_view logPath, std::span<const ctre::phoenix6::CANBus> canBuses);
};

}  // namespace devices
