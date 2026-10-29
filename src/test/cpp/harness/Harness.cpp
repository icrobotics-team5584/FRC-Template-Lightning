#include "harness/Harness.h"

#include "utilities/DriverStation.h"
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/datalog/DataLogReader.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/driverstation/internal/DriverStationBackend.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/Topic.hpp>
#include <wpi/simulation/DriverStationSim.hpp>
#include <wpi/simulation/SimDeviceSim.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/system/DataLogManager.hpp>
#include <wpi/tunables/TunableRegistry.hpp>

#include <catch2/catch_test_case_info.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>
#include <cctype>
#include <chrono>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <filesystem>
#include <memory>
#include <system_error>
#include <thread>
#include <vector>

#include "LoggedRobot.h"
#include "devices/ConfigWriter.h"
#include "devices/DeviceRegistry.h"

namespace harness {

namespace {

void EnableDriverStation() {
  wpi::sim::DriverStationSim::SetDsAttached(true);
  wpi::sim::DriverStationSim::SetEnabled(true);
  wpi::sim::DriverStationSim::NotifyNewData();
}

// The running test's name, for naming its log file.
std::string _testName = "log";

// Resets everything before each unit test.
// This is a listener not a fixture so all tests get it automatically. It resets before every run of
// a test case, as a test that uses GENERATE or SECTION runs once per generated value or section.
class ResetWorld : public Catch::EventListenerBase {
 public:
  using Catch::EventListenerBase::EventListenerBase;

  void testCasePartialStarting(const Catch::TestCaseInfo& test, uint64_t /*partNumber*/) override {
    _testName = test.name;

    wpi::cmd::CommandScheduler& scheduler = wpi::cmd::CommandScheduler::GetInstance();
    scheduler.CancelAll();
    scheduler.UnregisterAllSubsystems();
    // A test's button bindings would otherwise still fire in later tests.
    scheduler.GetDefaultButtonLoop()->Clear();

    devices::registry::Clear();
    // A destroyed SPARK frees its main sim device but not its encoder or feedforward ones, so a
    // SPARK rebuilt on the same CAN ID would inherit the last test's position, velocity and gains.
    wpi::sim::SimDeviceSim::ResetData();
    // Logged values stay in NetworkTables after their device is gone. A test that reuses a log
    // path would otherwise read the last test's values as its own.
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault();
    for (const wpi::nt::Topic& topic : nt.GetTopics()) {
      nt.GetEntry(topic.GetName()).Unpublish();
    }

    ::replay::Stop();
    replay::StopLogFile();
    // Fresh backends drop the last test's telemetry, which would otherwise skip a value this test
    // logs as unchanged.
    logging::backends::Register(wpi::DataLogManager::GetLog());

    // The clock is never restarted, only paused. Winding it back would strand every pending
    // notifier alarm in the future, including the one Phoenix uses to keep its devices enabled.
    if (!wpi::sim::IsTimingPaused()) {
      wpi::sim::PauseTiming();
    }
    // A replayed log file may have left the Driver Station in autonomous, or on an alliance.
    wpi::sim::DriverStationSim::ResetData();
    EnableDriverStation();
  }
};

CATCH_REGISTER_LISTENER(ResetWorld)

}  // namespace

void Setup() {
  wpi::sim::PauseTiming();
  // LoggedRobot's constructor does these, but tests don't build a robot.
  // It also calls StartDataLog, which tests leave out. StartDataLog ignores repeated calls, so it
  // would stay on the first test's log file after that file is closed.
  logging::backends::Register(wpi::DataLogManager::GetLog());
  LoggedRobot::SyncTimer();
  // Before the first loop, a logged value would be stamped with the real clock, which runs ahead of
  // the paused clock loops are stamped with. NetworkTables keeps the newest value, so it would
  // ignore what the first test logs on its first loops.
  LoggedRobot::MarkLoopStart();
  EnableDriverStation();
  // Phoenix 6 ignores control requests for about 100 ms after the Driver
  // Station enables, and it counts that in real seconds, so stepping the
  // WPILib clock does not cover it.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

namespace telemetry {

namespace {
wpi::nt::Value ReadValue(std::string_view path) {
  return wpi::nt::NetworkTableInstance::GetDefault()
    .GetEntry("/" + std::string(logging::backends::TELEMETRY_ROOT) + "/" + std::string(path))
    .GetValue();
}
}  // namespace

std::optional<double> ReadNumber(std::string_view path) {
  const wpi::nt::Value value = ReadValue(path);
  if (value.IsDouble()) {
    return value.GetDouble();
  }
  if (value.IsInteger()) {
    return static_cast<double>(value.GetInteger());
  }
  if (value.IsBoolean()) {
    return value.GetBoolean() ? 1.0 : 0.0;
  }
  return std::nullopt;
}

std::string ReadString(std::string_view path) {
  const wpi::nt::Value value = ReadValue(path);
  return value.IsString() ? std::string(value.GetString()) : std::string();
}

}  // namespace telemetry

namespace replay {

namespace {
// Open only between StartLogFile and StopLogFile.
std::unique_ptr<wpi::log::DataLogWriter> _logFile;
}  // namespace

std::string MakeLogFilePath(std::string_view label) {
  const std::filesystem::path dir = std::filesystem::current_path() / "logs";
  std::filesystem::create_directories(dir);
  return (dir / (std::string(label) + ".wpilog")).string();
}

std::string StartLogFile(std::string_view suffix) {
  // Catch2 test names can hold spaces and punctuation, which don't belong in a file name.
  std::string label = _testName + std::string(suffix);
  for (char& c : label) {
    if (!std::isalnum(static_cast<unsigned char>(c))) {
      c = '_';
    }
  }
  const std::string filePath = MakeLogFilePath(label);
  std::error_code ec;
  _logFile = std::make_unique<wpi::log::DataLogWriter>(filePath, ec);
  if (ec) {
    throw std::runtime_error("Could not open " + filePath + ": " + ec.message());
  }
  logging::backends::Register(*_logFile);
  return filePath;
}

void StopLogFile() {
  if (!_logFile) {
    return;
  }
  // Switched back first, as switching finishes the test log file's entries.
  logging::backends::Register(wpi::DataLogManager::GetLog());
  _logFile->Flush();
  _logFile->Stop();
  _logFile.reset();
}

void StartPlayback(std::string_view filePath) {
  ::replay::Start(filePath);
}

std::optional<double> ReadLastNumber(std::string_view filePath, std::string_view path) {
  wpi::log::DataLogReader reader{*wpi::util::MemoryBuffer::GetFile(filePath)};
  std::optional<double> last;
  int entryId = -1;
  for (const wpi::log::DataLogRecord& record : reader) {
    wpi::log::StartRecordData start;
    if (record.IsStart() && record.GetStartData(&start) && start.name == path) {
      entryId = start.entry;
    } else if (!record.IsControl() && record.GetEntry() == entryId) {
      double number = 0;
      int64_t integer = 0;
      bool boolean = false;
      if (record.GetDouble(&number)) {
        last = number;
      } else if (record.GetInteger(&integer)) {
        last = static_cast<double>(integer);
      } else if (record.GetBoolean(&boolean)) {
        last = boolean ? 1.0 : 0.0;
      }
    }
  }
  return last;
}

}  // namespace replay

void WaitForConfigWrites() {
  // Phoenix's sim crosses CAN in real time, so a busy machine can slow a write.
  // FAIL rather than REQUIRE, as a REQUIRE would count as an assertion on every loop of RunFor.
  if (!devices::ConfigWriter::WaitUntilAllLanded(std::chrono::seconds(2))) {
    FAIL("Config writes took over 2 seconds to land.");
  }
}

void RunFor(wpi::units::second_t duration) {
  for (wpi::units::second_t elapsed = 0_s; elapsed < duration;
       elapsed += LoggedRobot::LOOP_PERIOD) {
    // A real Driver Station sends a packet every loop, and a motor controller cuts its output
    // when those stop arriving. Without this a device goes quiet part way through a test.
    wpi::sim::DriverStationSim::NotifyNewData();

    // Writes out the last loop, as LoggedRobot does under replay. The test's log file is a
    // DataLogWriter too, and fails once it holds 1 MB unwritten.
    if (replay::_logFile) {
      replay::_logFile->Flush();
    }

    // Steps a playback the test started, as LoggedRobot does before each loop.
    ::replay::ReadNextLoop();
    if (::replay::IsActive()) {
      driverStation::Replay();
    }
    // LoggedRobot's loop does these two before RobotPeriodic, so the robot sees this loop's time
    // and Driver Station.
    LoggedRobot::MarkLoopStart();
    wpi::internal::DriverStationBackend::RefreshData();  // as IterativeRobotBase::LoopFunc does

    // On a robot a config write lands within a loop. Phoenix sim can take many loops when the
    // machine is busy, and the device would run on its old config meanwhile.
    WaitForConfigWrites();

    // Phoenix sim runs in real time, unlike the paused WPILib clock, so it needs real time to send
    // fresh frames. CTRE's unit testing docs wait like this between loops.
    // Errors aren't printed, as a new device's first wait always times out.
    // Skipped under replay, where reports come from the log file instead.
    const std::vector<ctre::phoenix6::BaseStatusSignal*> signals =
      devices::registry::MakePhoenixSignalList();
    if (!signals.empty() && !::replay::IsActive()) {
      // Phoenix usually feeds the enable itself, from a WPILib notifier. That notifier runs on the
      // paused WPILib clock, while the enable it feeds runs out in real time. So without this, a
      // Talon disables between tests, and between loops on a busy machine.
      if (wpi::RobotState::IsEnabled()) {
        ctre::phoenix6::unmanaged::FeedEnable(100_ms);
      }
      ctre::phoenix6::BaseStatusSignal::WaitForAll(20_ms, false, signals);
    }

    // Imitates Robot::RobotPeriodic(). Leaves out SimulationPeriodic(), as stepping SimArena here
    // would create an arena that outlives the test, and ArenaTest throws if one already exists.
    devices::registry::UpdateAllReports();
    devices::registry::ApplyAllTunes();
    wpi::cmd::CommandScheduler::GetInstance().Run();
    devices::registry::UpdateAllLogs();
    // IterativeRobotBase::LoopFunc does this last, after RobotPeriodic.
    wpi::tunables::TunableRegistry::Update();
    // LoggedRobot logs the Driver Station after the loop function.
    driverStation::Log();
    wpi::sim::StepTiming(LoggedRobot::LOOP_PERIOD);
  }
}

}  // namespace harness
