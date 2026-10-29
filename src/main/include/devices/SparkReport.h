// What a SPARK reports every loop, on top of the common MotorReport.
#pragma once

#include "devices/MotorReport.h"

namespace devices {

struct SparkReport {
  MotorReport common{};
  // Every active fault and warning, packed into one number each.
  // rev::spark::SparkBase::Faults(int) and Warnings(int) decode the bits.
  int faults{0};
  int warnings{0};

  // Logs every field into the table
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
  // Builds a report from what the device at logPath recorded on the current replayed loop.
  static SparkReport ReplayFrom(std::string_view logPath);
};

}  // namespace devices
