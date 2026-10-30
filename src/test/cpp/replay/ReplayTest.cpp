// Record a run, replay it, and check the robot code sees the values it ran on the first time.
//
// The motor still exists under replay. Its reports come from the input log file instead of the
// hardware, so every Get* on the vendor-neutral interface reads back what was recorded.
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLog.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/system/Timer.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/voltage.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

#include "devices/ICMotor.h"
#include "harness/Harness.h"
#include "harness/TestMotors.h"

namespace {

constexpr std::string_view MOTOR_PATH = "ReplayTest/Motor";
// Clear of the CAN IDs the real robot uses, like the other device tests.
constexpr int CAN_ID = 44;
constexpr int LOOPS = 10;
constexpr wpi::units::second_t LOOP = 20_ms;

// What one loop of a run reported. Enough fields to catch a read path that only wires up one.
struct Reading {
  double position;
  double velocity;
  double appliedVoltage;
  double torqueCurrent;

  bool operator==(const Reading&) const = default;
};

// Records a short run and returns what the motor reported on each loop.
std::vector<Reading> RecordARun() {
  std::vector<Reading> readings;
  std::unique_ptr<devices::ICMotor> motor = testMotors::MakeKraken(MOTOR_PATH, CAN_ID);
  motor->SetVoltage(3_V);
  for (int loop = 0; loop < LOOPS; loop++) {
    // Nothing drives a bare motor's simulation, so the test turns the rotor itself. Without
    // this the whole log file is zeros, and the replayed motor would match it by doing
    // nothing. The values only have to differ loop to loop for the comparison to mean
    // something, so they are made up rather than physical.
    motor->IterateSim(wpi::units::turns_per_second_t{1.0 * loop}, wpi::units::turn_t{0.25 * loop});
    harness::RunFor(LOOP);
    readings.push_back({motor->GetPosition().value(), motor->GetVelocity().value(),
      motor->GetAppliedVoltage().value(), motor->GetTorqueCurrent().value()});
  }
  return readings;
}

// A log file that holds only the motor's position, standing in for one made before the motor's
// other fields were logged.
std::string WriteLogWithOnlyPosition(int loops) {
  const std::string filePath = harness::replay::MakeLogFilePath("replay-partial");
  std::error_code ec;
  wpi::log::DataLogWriter log{filePath, ec};
  INFO("could not write " << filePath);
  CHECK_FALSE(ec);

  wpi::log::IntegerLogEntry timestamp{log, std::string(logging::backends::LOOP_TIMESTAMP_PATH)};
  wpi::log::DoubleLogEntry position{
    log, "Telemetry/" + std::string(MOTOR_PATH) + "/report/position"};
  for (int loop = 0; loop < loops; loop++) {
    const int64_t now = 20000 * (loop + 1);
    timestamp.Append(now, now * 1000);
    // Telemetry stores units in SI base units, so a position is stored in radians.
    position.Append(wpi::units::radian_t{2.5_tr}.value(), now * 1000);
  }

  log.Flush();
  log.Stop();
  return filePath;
}

}  // namespace

// The replayed motor is never given power and nothing turns its rotor, so the only way it can
// report the recorded run's motion is by reading it back out of the log file.
TEST_CASE("ReadsBackTheRecordedReport", "[ReplayTest]") {
  const std::string filePath = harness::replay::StartLogFile();
  const std::vector<Reading> recorded = RecordARun();
  harness::replay::StopLogFile();

  // A log file that never moved would be matched by a motor doing nothing, which would make
  // the comparison below pass with the read path ripped out.
  INFO("the recorded run never moved");
  REQUIRE(recorded.front() != recorded.back());
  // The run asked for 3 V, so the recorded applied voltage should show it.
  CHECK_THAT(recorded.back().appliedVoltage, Catch::Matchers::WithinAbs(3.0, 0.1));

  std::unique_ptr<devices::ICMotor> motor = testMotors::MakeKraken(MOTOR_PATH, CAN_ID);
  harness::replay::StartPlayback(filePath);

  for (int loop = 0; loop < LOOPS; loop++) {
    harness::RunFor(LOOP);
    const Reading replayed{motor->GetPosition().value(), motor->GetVelocity().value(),
      motor->GetAppliedVoltage().value(), motor->GetTorqueCurrent().value()};
    INFO("on loop " << loop);
    CHECK(replayed == recorded[loop]);
  }
}

// The clock only runs forwards, so a replay always starts later than the run it replays. Code that
// reads the time, eg a motion profile, still needs to read the time it ran on the first time.
TEST_CASE("ReplaysEachLoopAtItsRecordedTime", "[ReplayTest]") {
  const std::string filePath = harness::replay::StartLogFile();
  std::vector<double> recorded;
  for (int loop = 0; loop < LOOPS; loop++) {
    harness::RunFor(LOOP);
    recorded.push_back(wpi::Timer::GetTimestamp().value());
  }
  harness::replay::StopLogFile();

  harness::replay::StartPlayback(filePath);
  for (int loop = 0; loop < LOOPS; loop++) {
    harness::RunFor(LOOP);
    INFO("on loop " << loop);
    CHECK(wpi::Timer::GetTimestamp().value() == recorded[loop]);
  }
}

// This log file has no velocity, so velocity keeps its default and is listed as missing.
TEST_CASE("KeepsTheDefaultForAFieldNeverLogged", "[ReplayTest]") {
  const std::string filePath = WriteLogWithOnlyPosition(LOOPS);

  std::unique_ptr<devices::ICMotor> motor = testMotors::MakeKraken(MOTOR_PATH, CAN_ID);
  harness::replay::StartPlayback(filePath);
  harness::RunFor(LOOP);

  CHECK_THAT(motor->GetPosition().value(), Catch::Matchers::WithinULP(2.5, 4));
  CHECK_THAT(motor->GetVelocity().value(), Catch::Matchers::WithinULP(0.0, 4));
  CHECK_FALSE(replay::GetMissingFields().empty());
}

TEST_CASE("RunsExactlyTheRecordedNumberOfLoops", "[ReplayTest]") {
  const std::string filePath = WriteLogWithOnlyPosition(LOOPS);

  harness::replay::StartPlayback(filePath);
  // One loop at a time. Accumulating a duration would drift and run an extra loop.
  for (int loop = 0; loop < LOOPS; loop++) {
    harness::RunFor(LOOP);
    INFO("after loop " << loop);
    CHECK_FALSE(replay::IsFinished());
  }

  harness::RunFor(LOOP);
  CHECK(replay::IsFinished());
}

// A DataLogWriter holds 1 MB before it has to write to disk, and fails past that if nothing
// flushes it. This run logs about 2 MB.
TEST_CASE("RecordsAndReplaysARunLargerThanTheLogFileBuffer", "[ReplayTest]") {
  constexpr std::string_view LOG_PATH = "ReplayTest/Large";
  constexpr int FIELDS = 1000;
  constexpr int LARGE_LOOPS = 100;

  const std::string filePath = harness::replay::StartLogFile();
  for (int loop = 0; loop < LARGE_LOOPS; loop++) {
    harness::RunFor(LOOP);
    for (int field = 0; field < FIELDS; field++) {
      wpi::telemetry::GetTable(LOG_PATH).Log("field" + std::to_string(field), loop);
    }
  }
  harness::replay::StopLogFile();

  harness::replay::StartPlayback(filePath);
  harness::RunFor(LARGE_LOOPS * LOOP);

  CHECK(replay::ReadNumberField(LOG_PATH, "field999") == LARGE_LOOPS - 1);
}

TEST_CASE("IsInactiveUntilAPlaybackStarts", "[ReplayTest]") {
  CHECK_FALSE(replay::IsActive());
  CHECK_FALSE(replay::IsFinished());
}
