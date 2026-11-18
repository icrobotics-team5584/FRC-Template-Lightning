#include "utilities/DriverStation.h"

#include "utilities/logging/ReportFields.h"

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

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("enabled", report.enabled);
    run("autonomous", report.autonomous);
    run("test", report.test);
    run("eStop", report.eStop);
    run("fmsAttached", report.fmsAttached);
    run("dsAttached", report.dsAttached);
    run("allianceStation", report.allianceStation);
  }
};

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

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& joystick, auto run) {
    run("axes", joystick.axes);
    run("buttons", joystick.buttons);
    run("povs", joystick.povs);
    run("axesAvailable", joystick.axesAvailable);
    run("buttonsAvailable", joystick.buttonsAvailable);
    run("povsAvailable", joystick.povsAvailable);
  }
};

// Lets Telemetry find the shared LogTo when it logs a report from this namespace.
using logging::LogTo;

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
  const JoystickReport joystick = logging::ReplayFrom<JoystickReport>(logPath);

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
  const Report report = logging::ReplayFrom<Report>(std::string(LOG_PATH) + "/report");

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
