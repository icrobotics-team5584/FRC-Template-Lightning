// The values a Pigeon2 gyro reports every loop. A device reads hardware into one of these once each
// loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/angle.hpp>

namespace devices {

struct Pigeon2Report {
  bool isResponding{false};
  // The yaw the gyro sent, before any offset. Counter-clockwise positive. It keeps
  // counting past a full turn instead of wrapping.
  wpi::units::degree_t rawYaw{0};
  wpi::units::degree_t rawPitch{0};
  wpi::units::degree_t rawRoll{0};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("isResponding", report.isResponding);
    run("rawYaw", report.rawYaw);
    run("rawPitch", report.rawPitch);
    run("rawRoll", report.rawRoll);
    run("faultField", report.faultField);
  }
};

}  // namespace devices
