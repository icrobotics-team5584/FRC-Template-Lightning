// The values a CANcoder reports every loop. A device reads hardware into one of these once each
// loop, so we only get one, known sensed value per robot loop.
#pragma once

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <string>

namespace devices {

struct CANcoderReport {
  bool isResponding{false};
  // The angle after the magnet offset, which wraps at the config's discontinuity point.
  wpi::units::turn_t absolutePosition{0};
  wpi::units::turns_per_second_t velocity{0};
  // Phoenix's name for how well it can see the magnet, eg "Magnet_Green".
  std::string magnetHealth{};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};
  wpi::units::volt_t supplyVoltage{0};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("isResponding", report.isResponding);
    run("absolutePosition", report.absolutePosition);
    run("velocity", report.velocity);
    run("magnetHealth", report.magnetHealth);
    run("faultField", report.faultField);
    run("supplyVoltage", report.supplyVoltage);
  }
};

}  // namespace devices
