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

  // Lists every field with its name in the log file, starting with the common motor fields.
  // See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    MotorReport::ForEachField(report.common, run);
    run("faults", report.faults);
    run("warnings", report.warnings);
  }
};

}  // namespace devices
