#include "LoggedRobot.h"

#include "utilities/DriverStation.h"
#include "utilities/logging/Backends.h"
#include "utilities/logging/LoopTimestampedTelemetryBackend.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/driverstation/DriverStation.hpp>
#include <wpi/driverstation/internal/DriverStationBackend.hpp>
#include <wpi/hal/Notifier.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/system/DataLogManager.hpp>
#include <wpi/system/Errors.hpp>
#include <wpi/system/RobotController.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/util/Synchronization.h>
#include <tracy/Tracy.hpp>

#include <cstdio>
#include <exception>
#include <system_error>

namespace {

// The output log file under replay. Null when the robot is running live.
wpi::log::DataLog* _outputLogFile = nullptr;

}  // namespace

void LoggedRobot::MarkLoopStart() {
  // Live, this reads the raw clock, because wpi::Timer::GetTimestamp() returns the last loop's
  // timestamp once SyncTimer has run. Under replay, it uses the recorded time, so the output log
  // file lines up with the input log file. The clock can't be used for that, because it only steps
  // forward and the input log file was recorded before the replay started.
  // The time is rounded to whole microseconds, because the log file can't store anything finer.
  const int64_t micros = replay::IsActive()
                           ? static_cast<int64_t>(replay::GetLoopTimestamp().value())
                           : wpi::RobotController::GetMonotonicTime() / 1000;
  logging::backends::SetLoopTimestamp(wpi::units::microsecond_t{static_cast<double>(micros)});

  // Telemetry normally skips a value that hasn't changed, but replay needs the timestamp logged
  // every loop, even when two loops have the same timestamp.
  wpi::telemetry::KeepDuplicates(logging::backends::LOOP_TIMESTAMP_NAME);
  wpi::telemetry::Log(logging::backends::LOOP_TIMESTAMP_NAME, micros);
}

void LoggedRobot::SyncTimer() {
  wpi::RobotController::SetTimeSource([] {
    return static_cast<int64_t>(
      wpi::units::nanosecond_t{logging::backends::GetLoopTimestamp()}.value());
  });
}

bool LoggedRobot::StartReplay(const std::filesystem::path& inputLogFile) {
  try {
    replay::Start(inputLogFile.string());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return false;
  }

  std::filesystem::path outputLogFile = inputLogFile;
  outputLogFile.replace_filename("replay_" + inputLogFile.filename().string());
  std::error_code ec;
  // Static so it stays open for as long as the robot runs. Its destructor writes out whatever is
  // left when the program exits.
  static wpi::log::DataLogWriter outputLog{outputLogFile.string(), ec};
  if (ec) {
    std::fprintf(
      stderr, "Could not write %s: %s\n", outputLogFile.string().c_str(), ec.message().c_str());
    return false;
  }
  _outputLogFile = &outputLog;
  return true;
}

LoggedRobot::LoggedRobot() : IterativeRobotBase(LOOP_PERIOD) {
  if (replay::IsActive()) {
    // Pauses the clock, so only AdvanceToNextReplayedLoop moves it from here on. This can't go in
    // StartReplay with the rest of replay's setup, because StartReplay runs before the HAL is
    // initialized, and pausing before then crashes.
    wpi::sim::PauseTiming();
  } else {
    // Only a live run needs the notifier and DataLogManager. Under replay, nothing would wait on
    // the notifier, and StepTiming waits for every notifier, so it would hang.
    // DataLogManager would leave an empty log file behind, because replay writes a separate output
    // log file and exits before DataLogManager writes anything.
    int32_t status = 0;
    _notifier = HAL_CreateNotifier(&status);
    // NOLINTNEXTLINE(readability-else-after-return): the else is inside WPILib's macro.
    WPILIB_CheckErrorStatus(status, "CreateNotifier");
    HAL_SetNotifierName(_notifier, "LoggedRobot", &status);

    wpi::DataLogManager::Start();
  }
  // This runs after RobotBase's constructor registers WPILib's NetworkTables-only defaults, so ours
  // replace them. It also runs before the robot's devices are built, so the first thing they log
  // lands in the log file.
  wpi::log::DataLog& logFile = _outputLogFile ? *_outputLogFile : wpi::DataLogManager::GetLog();
  logging::backends::Register(logFile);
  // Logs WPILib's copy of the joysticks, so AdvantageScope's Joysticks tab can display them. Replay
  // reads the copy that driverStation::Log() writes instead.
  wpi::DriverStation::StartDataLog(logFile, true);
  SyncTimer();

  // Starts loop 0, which holds what devices read while the robot is being built. Each device fills
  // its first report in its constructor, so subsystem constructors can read sensors. Under replay,
  // the devices read loop 0 from the input log file instead.
  if (replay::IsActive()) {
    replay::ReadNextLoop();
  }
  MarkLoopStart();
}

LoggedRobot::~LoggedRobot() {
  if (_notifier != HAL_INVALID_HANDLE) {
    HAL_DestroyNotifier(_notifier);
  }
}

// Follows TimedRobot::StartCompetition, minus the extra callbacks TimedRobot can schedule.
void LoggedRobot::StartCompetition() {
  if constexpr (IsSimulation()) {
    SimulationInit();
  }
  std::puts("\n********** Robot program startup complete **********");
  wpi::internal::DriverStationBackend::ObserveUserProgramStarting();

  _nextLoopTime = wpi::RobotController::GetMonotonicTime();
  while (AdvanceToNextLoop()) {
    RunLoop();
  }
}

void LoggedRobot::RunLoop() {
  ZoneScopedN("RobotLoop");
  FrameMark;
  MarkLoopStart();
  LoopFunc();
  driverStation::Log();
}

void LoggedRobot::EndCompetition() {
  HAL_DestroyNotifier(_notifier);
  _notifier = HAL_INVALID_HANDLE;
}

bool LoggedRobot::AdvanceToNextLoop() {
  return replay::IsActive() ? AdvanceToNextReplayedLoop() : AdvanceToNextLiveLoop();
}

bool LoggedRobot::AdvanceToNextLiveLoop() {
  const auto period = static_cast<int64_t>(wpi::units::nanosecond_t{LOOP_PERIOD}.value());
  _nextLoopTime += period;

  int32_t status = 0;
  HAL_SetNotifierAlarm(_notifier, _nextLoopTime, 0, true, true, &status);
  // NOLINTNEXTLINE(readability-else-after-return): the else is inside WPILib's macro.
  WPILIB_CheckErrorStatus(status, "SetNotifierAlarm");
  if (WPI_WaitForObject(_notifier) == 0) {
    return false;  // EndCompetition destroyed the notifier.
  }
  const int64_t now = wpi::RobotController::GetMonotonicTime();
  // After an overrun, skips the loops it missed instead of running them back to back. TimedRobot
  // does the same.
  _nextLoopTime += (now - _nextLoopTime) / period * period;
  return true;
}

bool LoggedRobot::AdvanceToNextReplayedLoop() {
  // Writes out the loop just run. The output log file is a DataLogWriter, which only writes to disk
  // when flushed, and fails once it holds 1 MB.
  _outputLogFile->Flush();
  replay::ReadNextLoop();
  if (replay::IsFinished()) {
    return false;
  }
  // Steps the paused clock forward by the gap between the recorded loops, so other notifiers fire
  // at the times they would have during that gap. Their timing matches, but their inputs don't,
  // because the input log file only holds one set of values per loop.
  // A backwards gap is skipped, because the clock can only step forwards.
  const wpi::units::microsecond_t gap = replay::GetTimeSinceLastLoop();
  if (gap > 0_us) {
    wpi::sim::StepTiming(gap);
  }
  // This must run before the loop function, which reads the Driver Station first to pick the
  // robot's mode.
  driverStation::Replay();
  return true;
}
