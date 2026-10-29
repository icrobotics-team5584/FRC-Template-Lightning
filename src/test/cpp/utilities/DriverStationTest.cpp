// The Driver Station records its state and joysticks each loop, and replay puts them back on the
// same loop.
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/button/CommandXboxController.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/GenericHIDSim.hpp>
#include <wpi/simulation/XboxControllerSim.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstdint>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "harness/Harness.h"
#include "wpi/driverstation/Alliance.hpp"
#include "wpi/driverstation/GenericHID.hpp"
#include "wpi/driverstation/Joystick.hpp"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/POVDirection.hpp"
#include "wpi/driverstation/RobotState.hpp"

namespace {

constexpr wpi::units::second_t LOOP = 20_ms;

// A one-loop log file made with no Driver Station attached. Written by hand, because the harness
// keeps a Driver Station attached while it records.
std::string WriteLogWithNoDriverStation() {
  const std::string filePath = harness::replay::MakeLogFilePath("no-driver-station");
  std::error_code ec;
  wpi::log::DataLogWriter log{filePath, ec};
  INFO("could not write " << filePath);
  CHECK_FALSE(ec);

  constexpr int64_t NOW = 20000;
  wpi::log::IntegerLogEntry{log, std::string(logging::backends::LOOP_TIMESTAMP_PATH)}.Append(
    NOW, NOW * 1000);
  wpi::log::DoubleLogEntry{log, "Telemetry/driverStation/report/dsAttached"}.Append(0, NOW * 1000);

  log.Flush();
  log.Stop();
  return filePath;
}

}  // namespace

TEST_CASE("ReplaysAModeChangeOnTheRecordedLoop", "[DriverStationTest]") {
  const std::string filePath = harness::replay::StartLogFile();
  harness::RunFor(3 * LOOP);
  wpi::sim::DriverStationSim::SetRobotMode(wpi::hal::RobotMode::AUTONOMOUS);
  harness::RunFor(3 * LOOP);
  harness::replay::StopLogFile();

  // Replay has to switch autonomous on itself, so it starts off here.
  wpi::sim::DriverStationSim::SetRobotMode(wpi::hal::RobotMode::TELEOPERATED);

  harness::replay::StartPlayback(filePath);
  std::vector<bool> autonomousPerLoop;
  for (int loop = 0; loop < 6; loop++) {
    harness::RunFor(LOOP);
    autonomousPerLoop.push_back(wpi::RobotState::IsAutonomous());
  }

  CHECK(autonomousPerLoop == (std::vector<bool>{false, false, false, true, true, true}));
}

TEST_CASE("ReplaysAButtonPressOnTheRecordedLoop", "[DriverStationTest]") {
  int loop = 0;
  std::optional<int> commandStartLoop;
  wpi::cmd::CommandXboxController controller{0};
  controller.A().OnTrue(wpi::cmd::RunOnce([&] { commandStartLoop = loop; }));
  wpi::sim::XboxControllerSim driver{0};

  const std::string filePath = harness::replay::StartLogFile();
  for (loop = 0; loop < 6; loop++) {
    driver.SetAButton(loop >= 3);
    harness::RunFor(LOOP);
  }
  harness::replay::StopLogFile();
  REQUIRE(commandStartLoop == 3);

  // Replay has to press the button itself, so it starts released here.
  commandStartLoop.reset();
  driver.SetAButton(false);

  harness::replay::StartPlayback(filePath);
  for (loop = 0; loop < 6; loop++) {
    harness::RunFor(LOOP);
  }

  CHECK(commandStartLoop == 3);
}

TEST_CASE("ReplaysEveryKindOfJoystickInput", "[DriverStationTest]") {
  wpi::sim::GenericHIDSim sim{2};
  sim.SetAxesMaximumIndex(3);
  sim.SetRawAxis(1, 0.25);
  // Past bit 32, to check the whole 64-bit button mask survives. Not SetButtonsMaximumIndex(40),
  // which comes out as 8 buttons in WPILib 2027 alpha 7.
  sim.SetButtonsAvailable((uint64_t{1} << 40) - 1);
  sim.SetRawButton(37, true);
  sim.SetPOVsMaximumIndex(1);
  sim.SetPOV(0, wpi::POVDirection::DOWN_LEFT);

  wpi::Joystick joystick{2};
  const wpi::GenericHID& hid = joystick.GetHID();
  const std::string filePath = harness::replay::StartLogFile();
  harness::RunFor(LOOP);
  harness::replay::StopLogFile();
  const int axesAvailable = hid.GetAxesAvailable();
  const uint64_t buttonsAvailable = hid.GetButtonsAvailable();
  const int povsAvailable = hid.GetPOVsAvailable();

  wpi::sim::DriverStationSim::ResetData();

  harness::replay::StartPlayback(filePath);
  harness::RunFor(LOOP);

  CHECK(hid.GetAxesAvailable() == axesAvailable);
  CHECK(hid.GetButtonsAvailable() == buttonsAvailable);
  CHECK(hid.GetPOVsAvailable() == povsAvailable);
  CHECK_THAT(hid.GetRawAxis(1), Catch::Matchers::WithinULP(0.25, 4));
  CHECK(hid.GetRawButton(37));
  CHECK_FALSE(hid.GetRawButton(36));
  CHECK(hid.GetPOV(0) == wpi::POVDirection::DOWN_LEFT);
  CHECK(replay::GetMissingFields().empty());
}

TEST_CASE("ReplaysTheAllianceStation", "[DriverStationTest]") {
  wpi::sim::DriverStationSim::SetAllianceStationId(wpi::hal::AllianceStationID::RED_2);
  const std::string filePath = harness::replay::StartLogFile();
  harness::RunFor(LOOP);
  harness::replay::StopLogFile();

  wpi::sim::DriverStationSim::SetAllianceStationId(wpi::hal::AllianceStationID::BLUE_1);

  harness::replay::StartPlayback(filePath);
  harness::RunFor(LOOP);

  CHECK(wpi::MatchState::GetAlliance() == wpi::Alliance::RED);
  CHECK(wpi::MatchState::GetLocation() == 2);
}

TEST_CASE("ReplaysNoDriverStationAttached", "[DriverStationTest]") {
  harness::replay::StartPlayback(WriteLogWithNoDriverStation());
  harness::RunFor(LOOP);

  CHECK_FALSE(wpi::RobotState::IsDSAttached());
}
