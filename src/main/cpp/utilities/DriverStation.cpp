#include "utilities/DriverStation.h"

#include "utilities/replay/Replay.h"

#include <wpi/hal/DriverStation.h>
#include <wpi/hal/DriverStationTypes.h>
#include <wpi/hal/DriverStationTypes.hpp>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/telemetry/Telemetry.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

#include "wpi/driverstation/POVDirection.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/driverstation/internal/DriverStationBackend.hpp"

namespace driverStation {

namespace {

constexpr std::string_view LOG_PATH = "driverStation";
constexpr std::string_view JOYSTICKS_LOG_PATH = "driverStation/joysticks";

struct Report {
  bool enabled{false};
  bool autonomous{false};
  bool test{false};
  bool eStop{false};
  bool fmsAttached{false};
  bool dsAttached{false};
  // The usual wpi::MatchState calls split this into alliance and location. This keeps HAL's single
  // id instead, because that's what DriverStationSim takes back under replay.
  wpi::hal::AllianceStationID allianceStation{wpi::hal::AllianceStationID::UNKNOWN};

  // Logs every field into the table, eg wpi::telemetry::GetTable(LOG_PATH).Log("report", report).
  void LogTo(wpi::telemetry::TelemetryTable& table) const;
};

// Every field the Driver Station logs, with its name in the log file. Log and Replay both go
// through this list, so each name is written only here.
// runPerField is a function, called once per field with the field's name and the field.
void ForEachLogField(auto& report, auto runPerField) {
  runPerField("enabled", report.enabled);
  runPerField("autonomous", report.autonomous);
  runPerField("test", report.test);
  runPerField("eStop", report.eStop);
  runPerField("fmsAttached", report.fmsAttached);
  runPerField("dsAttached", report.dsAttached);
  runPerField("allianceStation", report.allianceStation);
}

void Report::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachLogField(*this, [&](std::string_view name, const auto& value) {
    // Telemetry can't log an enum, so it goes in as its number.
    if constexpr (std::is_enum_v<std::decay_t<decltype(value)>>) {
      table.Log(name, static_cast<int32_t>(value));
    } else {
      table.Log(name, value);
    }
  });
}

// The HAL's button masks are uint64_t, one bit per button.
constexpr int MAX_JOYSTICK_BUTTONS = 64;

// One joystick port's inputs on this loop. Arrays are full length whatever is plugged in, so the
// log layout never changes. An input that isn't available reads as zero.
struct JoystickReport {
  std::array<float, HAL_MAX_JOYSTICK_AXES> axes{};
  std::array<bool, MAX_JOYSTICK_BUTTONS> buttons{};
  // Each POV is a wpi::POVDirection, as a number.
  std::array<int64_t, HAL_MAX_JOYSTICK_POVS> povs{};
  // The HAL keeps these as bitmasks, but they're logged as booleans. Replay reads numbers back as
  // doubles, which would lose the top bits of a 64-bit button mask.
  std::array<bool, HAL_MAX_JOYSTICK_AXES> axesAvailable{};
  std::array<bool, MAX_JOYSTICK_BUTTONS> buttonsAvailable{};
  std::array<bool, HAL_MAX_JOYSTICK_POVS> povsAvailable{};

  void LogTo(wpi::telemetry::TelemetryTable& table) const;
};

// Lists every field a joystick logs, like ForEachLogField does for the report.
void ForEachJoystickLogField(auto& joystick, auto runPerField) {
  runPerField("axes", joystick.axes);
  runPerField("buttons", joystick.buttons);
  runPerField("povs", joystick.povs);
  runPerField("axesAvailable", joystick.axesAvailable);
  runPerField("buttonsAvailable", joystick.buttonsAvailable);
  runPerField("povsAvailable", joystick.povsAvailable);
}

void JoystickReport::LogTo(wpi::telemetry::TelemetryTable& table) const {
  ForEachJoystickLogField(
    *this, [&](std::string_view name, const auto& values) { table.Log(name, values); });
}

bool IsBitSet(uint64_t mask, int bit) {
  return (mask >> bit) & 1U;
}

// The bitmask the HAL uses for availability, eg {true, false, true} is 0b101.
uint64_t MakeMask(std::span<const bool> available) {
  uint64_t mask = 0;
  for (size_t bit = 0; bit < available.size(); bit++) {
    if (available[bit]) {
      mask |= uint64_t{1} << bit;
    }
  }
  return mask;
}

// Reads WPILib's copy from the start of this loop, so a Driver Station packet arriving mid-loop
// can't make the log disagree with what the robot code saw.
JoystickReport ReadJoystick(int port) {
  using Backend = wpi::internal::DriverStationBackend;
  JoystickReport joystick;

  const uint64_t axesAvailable = Backend::GetStickAxesAvailable(port);
  for (int axis = 0; axis < HAL_MAX_JOYSTICK_AXES; axis++) {
    joystick.axesAvailable[axis] = IsBitSet(axesAvailable, axis);
    if (joystick.axesAvailable[axis]) {
      joystick.axes[axis] = static_cast<float>(Backend::GetStickAxis(port, axis));
    }
  }

  const uint64_t buttonsAvailable = Backend::GetStickButtonsAvailable(port);
  const uint64_t buttons = Backend::GetStickButtons(port);
  for (int button = 0; button < MAX_JOYSTICK_BUTTONS; button++) {
    joystick.buttonsAvailable[button] = IsBitSet(buttonsAvailable, button);
    joystick.buttons[button] = IsBitSet(buttons, button);
  }

  const uint64_t povsAvailable = Backend::GetStickPOVsAvailable(port);
  for (int pov = 0; pov < HAL_MAX_JOYSTICK_POVS; pov++) {
    joystick.povsAvailable[pov] = IsBitSet(povsAvailable, pov);
    if (joystick.povsAvailable[pov]) {
      joystick.povs[pov] = static_cast<int64_t>(Backend::GetStickPOV(port, pov));
    }
  }
  return joystick;
}

void ReplayJoystick(int port) {
  const std::string logPath = std::string(JOYSTICKS_LOG_PATH) + "/" + std::to_string(port);
  JoystickReport joystick;
  ForEachJoystickLogField(joystick,
    [&](std::string_view name, auto& values) { replay::ReadField(logPath, name, values); });

  using Sim = wpi::sim::DriverStationSim;
  for (int axis = 0; axis < HAL_MAX_JOYSTICK_AXES; axis++) {
    Sim::SetJoystickAxis(port, axis, joystick.axes[axis]);
  }
  for (int button = 0; button < MAX_JOYSTICK_BUTTONS; button++) {
    Sim::SetJoystickButton(port, button, joystick.buttons[button]);
  }
  for (int pov = 0; pov < HAL_MAX_JOYSTICK_POVS; pov++) {
    Sim::SetJoystickPOV(port, pov, static_cast<wpi::POVDirection>(joystick.povs[pov]));
  }
  Sim::SetJoystickAxesAvailable(port, static_cast<int>(MakeMask(joystick.axesAvailable)));
  Sim::SetJoystickButtonsAvailable(port, MakeMask(joystick.buttonsAvailable));
  Sim::SetJoystickPOVsAvailable(port, static_cast<int>(MakeMask(joystick.povsAvailable)));
}

Report ReadReport() {
  int32_t status = 0;
  return {
    .enabled = wpi::RobotState::IsEnabled(),
    .autonomous = wpi::RobotState::IsAutonomous(),
    .test = wpi::RobotState::IsUtility(),
    .eStop = wpi::RobotState::IsEStopped(),
    .fmsAttached = wpi::RobotState::IsFMSAttached(),
    .dsAttached = wpi::RobotState::IsDSAttached(),
    .allianceStation = static_cast<wpi::hal::AllianceStationID>(HAL_GetAllianceStation(&status)),
  };
}

}  // namespace

void Log() {
  wpi::telemetry::GetTable(LOG_PATH).Log("report", ReadReport());
  wpi::telemetry::TelemetryTable& joysticks = wpi::telemetry::GetTable(JOYSTICKS_LOG_PATH);
  for (int port = 0; port < HAL_MAX_JOYSTICKS; port++) {
    joysticks.Log(std::to_string(port), ReadJoystick(port));
  }
}

void Replay() {
  const std::string reportPath = std::string(LOG_PATH) + "/report";
  Report report;
  ForEachLogField(report,
    [&](std::string_view name, auto& value) { replay::ReadField(reportPath, name, value); });

  wpi::sim::DriverStationSim::SetEnabled(report.enabled);
  wpi::sim::DriverStationSim::SetRobotMode(report.autonomous ? wpi::hal::RobotMode::AUTONOMOUS
                                           : report.test     ? wpi::hal::RobotMode::UTILITY
                                                             : wpi::hal::RobotMode::TELEOPERATED);
  wpi::sim::DriverStationSim::SetEStop(report.eStop);
  wpi::sim::DriverStationSim::SetFmsAttached(report.fmsAttached);
  wpi::sim::DriverStationSim::SetAllianceStationId(report.allianceStation);
  for (int port = 0; port < HAL_MAX_JOYSTICKS; port++) {
    ReplayJoystick(port);
  }
  wpi::sim::DriverStationSim::NotifyNewData();
  // NotifyNewData marks the Driver Station as attached, like a real packet would. We overwrite it
  // with the recorded value afterwards, so a log file made with no Driver Station replays without
  // one.
  wpi::sim::DriverStationSim::SetDsAttached(report.dsAttached);
}

}  // namespace driverStation
