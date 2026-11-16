// The values a motor reports every loop. A device reads hardware into one of
// these once each loop, so we only get one, known sensed value per robot loop.
//
// Reports are values coming from a motor controller into the main robot code.
// See MotorIntent for values going from the main robot code to motor controllers.
//
// The same quantity can appear in both. Eg, voltage as an intent is what we asked for,
// voltage in a report is what the motor says it did.
#pragma once

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/units/voltage.hpp>

namespace devices {

struct MotorReport {
  bool isResponding{false};
  wpi::units::turn_t position{0};
  wpi::units::turns_per_second_t velocity{0};
  wpi::units::volt_t appliedVolts{0};
  wpi::units::ampere_t torqueCurrent{0};
  wpi::units::celsius_t temperature{0};
  // A profiled move's current setpoint, not the final target.
  wpi::units::turn_t profilePositionTarget{0};
  wpi::units::turns_per_second_t profileVelocityTarget{0};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("isResponding", report.isResponding);
    run("position", report.position);
    run("velocity", report.velocity);
    run("appliedVolts", report.appliedVolts);
    run("torqueCurrent", report.torqueCurrent);
    run("temperature", report.temperature);
    run("profilePositionTarget", report.profilePositionTarget);
    run("profileVelocityTarget", report.profileVelocityTarget);
  }
};

}  // namespace devices
