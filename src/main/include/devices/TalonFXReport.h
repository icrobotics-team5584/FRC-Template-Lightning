// What a TalonFX reports every loop, on top of the common MotorReport.
#pragma once

#include <wpi/units/current.hpp>

#include <string>

#include "devices/MotorReport.h"

namespace devices {

struct TalonFXReport {
  MotorReport common{};
  wpi::units::ampere_t supplyCurrent{0};
  // The exact Phoenix control mode, eg, "MotionMagicVoltage".
  std::string phoenixControlMode{};
  // In the units of the running control mode, eg, turns for position, turns per second for
  // velocity.
  double closedLoopReference{0};
  double closedLoopError{0};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};

  // Lists every field with its name in the log file, starting with the common motor fields.
  // See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    MotorReport::ForEachField(report.common, run);
    run("supplyCurrent", report.supplyCurrent);
    run("phoenixControlMode", report.phoenixControlMode);
    run("closedLoopReference", report.closedLoopReference);
    run("closedLoopError", report.closedLoopError);
    run("faultField", report.faultField);
  }
};

}  // namespace devices
