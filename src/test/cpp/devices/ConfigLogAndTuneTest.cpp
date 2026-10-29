// A motor logs its config by name under config/, and its gains, profile constraints, current
// limit and idle mode can be tuned from a dashboard under tunable/.
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <numbers>
#include <optional>
#include <rev/SparkFlex.h>
#include <rev/SparkMax.h>
#include <string>
#include <string_view>
#include <thread>

#include "LoggedRobot.h"
#include "devices/SparkConfig.h"
#include "devices/SparkMotor.h"
#include "devices/TalonFXMotor.h"
#include "harness/Harness.h"

namespace {

using Catch::Matchers::WithinAbs;

constexpr double RADIANS_PER_TURN = 2 * std::numbers::pi;

// A config field's logged value. Units read back in SI base units, eg a turn_t in radians.
std::optional<double> ReadConfig(std::string_view logPath, std::string_view name) {
  return harness::telemetry::ReadNumber(std::string(logPath) + "/config/" + std::string(name));
}

std::optional<double> ReadTunable(std::string_view logPath, std::string_view name) {
  return harness::telemetry::ReadNumber(std::string(logPath) + "/tunable/" + std::string(name));
}

// A tune reaches its tunable at the end of a loop, and the motor queues its write at the start of
// the next.
void RunUntilTuneApplied() {
  harness::RunFor(2 * LoggedRobot::LOOP_PERIOD);
  harness::WaitForConfigWrites();
}

// Tunes a tunable the way a dashboard would, through its NetworkTables topic.
wpi::nt::DoublePublisher MakeDashboard(std::string_view logPath, std::string_view name) {
  return wpi::nt::NetworkTableInstance::GetDefault()
    .GetDoubleTopic("/Telemetry/" + std::string(logPath) + "/tunable/" + std::string(name))
    .Publish();
}

// Reads a config group back from the Talon, retrying if the read fails.
// The read crosses simulated CAN in real time, so it can fail on a busy machine.
template <typename Group>
bool Refresh(ctre::phoenix6::hardware::TalonFX& talon, Group& group) {
  for (int attempt = 0; attempt < 5; attempt++) {
    if (talon.GetConfigurator().Refresh(group).IsOK()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

ctre::phoenix6::configs::TalonFXConfiguration MakeTalonConfig() {
  ctre::phoenix6::configs::TalonFXConfiguration config;
  config.Slot0.kP = 2.0;
  config.Slot0.kG = 0.4;
  config.MotionMagic.MotionMagicCruiseVelocity = 3_tps;
  config.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.StatorCurrentLimit = 80_A;
  config.Feedback.SensorToMechanismRatio = 9.0;
  config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
  config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 5_tr;
  return config;
}

devices::spark::FlexConfig MakeSparkConfig() {
  devices::spark::FlexConfig config;
  devices::spark::BaseConfig& base = config.base;
  base.gearRatio = 9.0;
  base.inverted = true;
  base.idleMode = rev::spark::SparkBaseConfig::IdleMode::kBrake;
  base.closedLoop.slot0.p = 4.0;
  base.closedLoop.slot0.maxMotion.cruiseVelocity = 3_tps;
  base.smartCurrentLimit = {.stallLimit = 60_A, .freeLimit = 30_A};
  return config;
}

TEST_CASE("AppliesADashboardTuneToTheTalon", "[ConfigTune]") {
  devices::TalonFXMotor motor{"TuneTalon", wpi::CANPort::CAN_S2, 7, MakeTalonConfig()};
  auto* talon = motor.As<ctre::phoenix6::hardware::TalonFX>();
  talon->GetConfigurator().DefaultTimeoutSeconds = 1_s;
  wpi::nt::DoublePublisher kP = MakeDashboard("TuneTalon", "Slot0/kP");
  wpi::nt::DoublePublisher limit = MakeDashboard("TuneTalon", "CurrentLimits/StatorCurrentLimit");

  kP.Set(6.0);
  limit.Set(50.0);
  RunUntilTuneApplied();

  ctre::phoenix6::configs::TalonFXConfiguration actual;
  REQUIRE(Refresh(*talon, actual.Slot0));
  REQUIRE(Refresh(*talon, actual.CurrentLimits));
  CHECK(actual.Slot0.kP == 6.0);
  // The rest of the group keeps what was applied.
  // Phoenix stores gains with less precision than a double.
  CHECK_THAT(actual.Slot0.kG.value(), WithinAbs(0.4, 1e-3));
  CHECK(actual.CurrentLimits.StatorCurrentLimit == 50_A);
  CHECK(ReadConfig("TuneTalon", "Slot0/kP") == 6.0);
  CHECK(ReadConfig("TuneTalon", "CurrentLimits/StatorCurrentLimit") == 50.0);
}

TEST_CASE("AppliesADashboardTuneToTheSpark", "[ConfigTune]") {
  devices::SparkFlexMotor motor{"TuneSpark", wpi::CANPort::CAN_S2, 8, MakeSparkConfig()};
  auto& actual = motor.As<rev::spark::SparkFlex>()->configAccessor;
  wpi::nt::DoublePublisher p = MakeDashboard("TuneSpark", "closedLoop/slot0/p");

  p.Set(6.0);
  RunUntilTuneApplied();

  // REV's gain is duty cycle per motor turn: ours divided by the gear ratio and 12 V.
  CHECK_THAT(actual.closedLoop.GetP(rev::spark::kSlot0), WithinAbs(6.0 / 9.0 / 12.0, 1e-6));
  CHECK(ReadConfig("TuneSpark", "closedLoop/slot0/p") == 6.0);
  // Every SPARK write carries an idle mode, and a tune keeps the applied one.
  CHECK(actual.GetIdleMode() == rev::spark::SparkBaseConfig::IdleMode::kBrake);

  wpi::nt::BooleanPublisher brake =
    wpi::nt::NetworkTableInstance::GetDefault()
      .GetBooleanTopic("/Telemetry/TuneSpark/tunable/idleModeIsBrake")
      .Publish();
  brake.Set(false);
  RunUntilTuneApplied();
  CHECK(actual.GetIdleMode() == rev::spark::SparkBaseConfig::IdleMode::kCoast);
  CHECK(harness::telemetry::ReadString("TuneSpark/config/idleMode") == "Coast");
}

// Replays a log file written by run(), with the output log file at the returned file path.
// NetworkTables can't be read back under replay: it keeps the newest value, and replayed values
// carry the older recorded loop timestamps.
template <typename Run>
std::string Replay(const std::string& inputFilePath, Run run) {
  harness::replay::StartPlayback(inputFilePath);
  const std::string outputFilePath = harness::replay::StartLogFile("_replay");
  run();
  harness::replay::StopLogFile();
  return outputFilePath;
}

// The tunable log only holds dashboard tunes, so a change the code made has to survive replay.
TEST_CASE("KeepsACodeChangeUnderReplay", "[ConfigTune]") {
  constexpr std::string_view STALL_LIMIT =
    "Telemetry/CodeChange/config/smartCurrentLimit/stallLimit";
  auto run = [] {
    devices::SparkFlexMotor motor{"CodeChange", wpi::CANPort::CAN_S2, 9, MakeSparkConfig()};
    devices::Motor& common = motor;
    for (int loop = 0; loop < 5; loop++) {
      if (loop == 2) {
        common.SetStatorCurrentLimit(30_A);
      }
      harness::RunFor(LoggedRobot::LOOP_PERIOD);
    }
    harness::WaitForConfigWrites();
    return motor.As<rev::spark::SparkFlex>()->configAccessor.GetSmartCurrentLimit();
  };

  const std::string inputFilePath = harness::replay::StartLogFile();
  CHECK(run() == 30);
  harness::replay::StopLogFile();
  CHECK(harness::replay::ReadLastNumber(inputFilePath, STALL_LIMIT) == 30.0);

  int replayed = 0;
  const std::string outputFilePath = Replay(inputFilePath, [&] { replayed = run(); });
  CHECK(replayed == 30);
  CHECK(harness::replay::ReadLastNumber(outputFilePath, STALL_LIMIT) == 30.0);
}

TEST_CASE("ReplaysADashboardTune", "[ConfigTune]") {
  constexpr std::string_view P = "Telemetry/ReplayTune/config/closedLoop/slot0/p";
  auto run = [](double tunedValue) {
    devices::SparkFlexMotor motor{"ReplayTune", wpi::CANPort::CAN_S2, 10, MakeSparkConfig()};
    wpi::nt::DoublePublisher dashboard = MakeDashboard("ReplayTune", "closedLoop/slot0/p");
    for (int loop = 0; loop < 5; loop++) {
      if (loop == 2) {
        dashboard.Set(tunedValue);
      }
      harness::RunFor(LoggedRobot::LOOP_PERIOD);
    }
    harness::WaitForConfigWrites();
    return motor.As<rev::spark::SparkFlex>()->configAccessor.closedLoop.GetP(rev::spark::kSlot0);
  };

  const std::string inputFilePath = harness::replay::StartLogFile();
  const double live = run(6.0);
  harness::replay::StopLogFile();
  REQUIRE_THAT(live, WithinAbs(6.0 / 9.0 / 12.0, 1e-6));

  double replayed = 0;
  // A dashboard tune under replay is ignored.
  const std::string outputFilePath = Replay(inputFilePath, [&] { replayed = run(99.0); });
  CHECK(replayed == live);
  CHECK(harness::replay::ReadLastNumber(outputFilePath, P) == 6.0);
}

// FillLoggedRevDefaults claims to write only REV's own defaults, so an ApplyConfig of an empty
// config leaves every logged field where a never-configured SPARK has it. A REVLib update that
// moves a default fails here.
template <typename Spark, typename Motor, typename Config>
void CheckLoggedRevDefaults(int unconfiguredId, int appliedId) {
  Spark unconfigured{
    wpi::CANPort::CAN_S2, unconfiguredId, rev::spark::SparkLowLevel::MotorType::kBrushless};
  Motor applied{"RevDefaults", wpi::CANPort::CAN_S2, appliedId, Config{}};
  harness::WaitForConfigWrites();
  auto& expected = unconfigured.configAccessor;
  auto& actual = applied.template As<Spark>()->configAccessor;

  CHECK(actual.GetInverted() == expected.GetInverted());
  CHECK(actual.GetSmartCurrentLimit() == expected.GetSmartCurrentLimit());
  CHECK(actual.GetSmartCurrentFreeLimit() == expected.GetSmartCurrentFreeLimit());
  CHECK(actual.GetSmartCurrentRPMLimit() == expected.GetSmartCurrentRPMLimit());
  for (rev::spark::ClosedLoopSlot slot :
    {rev::spark::kSlot0, rev::spark::kSlot1, rev::spark::kSlot2, rev::spark::kSlot3}) {
    INFO("slot " << static_cast<int>(slot));
    CHECK(actual.closedLoop.GetP(slot) == expected.closedLoop.GetP(slot));
    CHECK(actual.closedLoop.GetI(slot) == expected.closedLoop.GetI(slot));
    CHECK(actual.closedLoop.GetD(slot) == expected.closedLoop.GetD(slot));
    CHECK(actual.closedLoop.feedForward.getkS(slot) == expected.closedLoop.feedForward.getkS(slot));
    CHECK(actual.closedLoop.feedForward.getkV(slot) == expected.closedLoop.feedForward.getkV(slot));
    CHECK(actual.closedLoop.feedForward.getkA(slot) == expected.closedLoop.feedForward.getkA(slot));
    CHECK(actual.closedLoop.maxMotion.GetMaxAcceleration(slot) ==
          expected.closedLoop.maxMotion.GetMaxAcceleration(slot));
  }
  CHECK(actual.closedLoop.feedForward.getkG() == expected.closedLoop.feedForward.getkG());
  CHECK(actual.closedLoop.feedForward.getkCos() == expected.closedLoop.feedForward.getkCos());
  CHECK(actual.closedLoop.maxMotion.GetCruiseVelocity() ==
        expected.closedLoop.maxMotion.GetCruiseVelocity());
  CHECK(actual.softLimit.GetForwardSoftLimit() == expected.softLimit.GetForwardSoftLimit());
  CHECK(actual.softLimit.GetForwardSoftLimitEnabled() ==
        expected.softLimit.GetForwardSoftLimitEnabled());
  CHECK(actual.softLimit.GetReverseSoftLimit() == expected.softLimit.GetReverseSoftLimit());
  CHECK(actual.softLimit.GetReverseSoftLimitEnabled() ==
        expected.softLimit.GetReverseSoftLimitEnabled());
}

}  // namespace
