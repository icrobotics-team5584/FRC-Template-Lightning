// Typed configuration and shared adjustments must preserve unrelated controller settings.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <concepts>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <limits>
#include <memory>
#include <rev/SparkFlex.h>
#include <rev/SparkMax.h>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>

#include "devices/SparkConfig.h"
#include "devices/SparkMotor.h"
#include "devices/TalonFXMotor.h"
#include "harness/Harness.h"

namespace {

// Reads a config group back from the Talon, retrying if the read fails.
// A wrong value still fails the caller's check. Only a failed read is retried.
template <std::derived_from<ctre::phoenix6::configs::ParentConfiguration> Group>
bool Refresh(ctre::phoenix6::hardware::TalonFX& talon, Group& group) {
  // The read crosses simulated CAN in real time, so it can fail on a busy machine. Some failures
  // return at once rather than waiting out the timeout, hence the pause.
  for (int attempt = 0; attempt < 5; attempt++) {
    if (talon.GetConfigurator().Refresh(group).IsOK()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

template <typename Motor, typename Config>
concept CanApplyConfig =
  requires(Motor& motor, const Config& config) { motor.ApplyConfig(config); };

template <typename Motor, typename Config>
constexpr bool CanConstruct =
  std::is_constructible_v<Motor, std::string_view, wpi::CANPort, int, const Config&>;

// Gains are volts per mechanism turn, or per mechanism turn per second. REV's are duty cycle per
// motor turn, or per motor RPM.
TEST_CASE("ScalesGainsAndLimitsToMotorUnits", "[SparkGearRatio]") {
  devices::spark::FlexConfig config;
  config.base.gearRatio = 9.0;
  config.base.voltageCompensation = 10_V;
  config.base.closedLoop.slot0.p = 0.9;
  config.base.closedLoop.slot0.iZone = 2_tr;
  config.base.closedLoop.slot0.maxMotion.cruiseVelocity = 2_tps;
  config.base.closedLoop.slot1.p = 0.9;
  config.base.closedLoop.slot1.iZone = 2_tps;
  config.base.closedLoop.slot1.feedForward.kV = 0.9;
  config.base.softLimit.forwardSoftLimit = 3_tr;

  devices::SparkFlexMotor motor{
    "SparkScaling", wpi::CANPort::CAN_S2, 56, devices::spark::FlexConfig{}};
  motor.ApplyConfig(config);
  harness::WaitForConfigWrites();
  auto& actual = motor.As<rev::spark::SparkFlex>()->configAccessor;
  CHECK_THAT(actual.closedLoop.GetP(rev::spark::kSlot0), Catch::Matchers::WithinAbs(0.01, 1e-6));
  CHECK_THAT(
    actual.closedLoop.GetIZone(rev::spark::kSlot0), Catch::Matchers::WithinAbs(18.0, 1e-6));
  CHECK_THAT(actual.closedLoop.maxMotion.GetCruiseVelocity(rev::spark::kSlot0),
    Catch::Matchers::WithinAbs(1080.0, 1e-3));
  CHECK_THAT(
    actual.closedLoop.GetP(rev::spark::kSlot1), Catch::Matchers::WithinAbs(0.9 / 5400.0, 1e-9));
  CHECK_THAT(
    actual.closedLoop.GetIZone(rev::spark::kSlot1), Catch::Matchers::WithinAbs(1080.0, 1e-3));
  CHECK_THAT(actual.closedLoop.feedForward.getkV(rev::spark::kSlot1),
    Catch::Matchers::WithinAbs(0.9 / 540.0, 1e-6));
  CHECK_THAT(actual.softLimit.GetForwardSoftLimit(), Catch::Matchers::WithinAbs(27.0, 1e-6));
}

void CheckSimUnits(devices::Motor& motor) {
  // Let the status signals and encoder filters settle through the normal periodic.
  for (int i = 0; i < 25; ++i) {
    motor.IterateSim(2_tps, 3_tr);
    harness::RunFor(20_ms);
  }
  CHECK_THAT(motor.GetPosition().value(), Catch::Matchers::WithinAbs(3.0, 0.05));
  CHECK_THAT(motor.GetVelocity().value(), Catch::Matchers::WithinAbs(2.0, 0.05));
}

// These are compile-time API guarantees, including rejection through the shared interface.
static_assert(CanConstruct<devices::TalonFXMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(CanConstruct<devices::SparkMaxMotor, devices::spark::MaxConfig>);
static_assert(CanConstruct<devices::SparkFlexMotor, devices::spark::FlexConfig>);
static_assert(!CanConstruct<devices::TalonFXMotor, devices::spark::MaxConfig>);
static_assert(!CanConstruct<devices::TalonFXMotor, devices::spark::FlexConfig>);
static_assert(!CanConstruct<devices::SparkMaxMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(
  !CanConstruct<devices::SparkFlexMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(!CanConstruct<devices::SparkMaxMotor, devices::spark::FlexConfig>);
static_assert(!CanConstruct<devices::SparkFlexMotor, devices::spark::MaxConfig>);
static_assert(CanApplyConfig<devices::TalonFXMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(CanApplyConfig<devices::SparkMaxMotor, devices::spark::MaxConfig>);
static_assert(CanApplyConfig<devices::SparkFlexMotor, devices::spark::FlexConfig>);
static_assert(!CanApplyConfig<devices::TalonFXMotor, devices::spark::MaxConfig>);
static_assert(!CanApplyConfig<devices::TalonFXMotor, devices::spark::FlexConfig>);
static_assert(
  !CanApplyConfig<devices::SparkMaxMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(
  !CanApplyConfig<devices::SparkFlexMotor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(!CanApplyConfig<devices::SparkMaxMotor, devices::spark::FlexConfig>);
static_assert(!CanApplyConfig<devices::SparkFlexMotor, devices::spark::MaxConfig>);
static_assert(!CanApplyConfig<devices::Motor, ctre::phoenix6::configs::TalonFXConfiguration>);
static_assert(!CanApplyConfig<devices::Motor, devices::spark::MaxConfig>);
static_assert(!CanApplyConfig<devices::Motor, devices::spark::FlexConfig>);

template <typename Motor, typename Config, typename Native>
void CheckSparkConfig() {
  Config config;
  config.base.gearRatio = 9.0;
  config.base.inverted = true;
  // Voltage compensation defaults to 12 V, so a REV gain is 12 times smaller than ours.
  config.base.closedLoop.slot0.p = 0.25 * 9.0 * 12.0;
  config.base.smartCurrentLimit = {80_A, 20_A};
  config.base.limitSwitch.forwardLimitSwitchTriggerBehavior =
    rev::spark::LimitSwitchConfig::Behavior::kStopMovingMotor;
  Motor motor{"SparkConfig", wpi::CANPort::CAN_S2, 55, Config{}};
  devices::Motor& common = motor;
  auto* spark = motor.template As<Native>();
  auto& actual = spark->configAccessor;
  harness::WaitForConfigWrites();
  CHECK(actual.signals.GetFaultsPeriodMs() == 20);
  motor.ApplyConfig(config);
  CheckSimUnits(motor);

  common.SetIdleMode(devices::IdleMode::BRAKE);
  harness::WaitForConfigWrites();
  CHECK(actual.GetSmartCurrentLimit() == 80);
  CHECK(actual.GetSmartCurrentFreeLimit() == 20);

  common.SetStatorCurrentLimit(wpi::units::ampere_t{37.9});
  harness::WaitForConfigWrites();
  CHECK(actual.GetIdleMode() == rev::spark::SparkBaseConfig::IdleMode::kBrake);
  CHECK(actual.GetSmartCurrentLimit() == 37);
  CHECK(actual.GetSmartCurrentFreeLimit() == 37);
  CHECK(actual.GetInverted());
  CHECK(actual.limitSwitch.GetForwardLimitSwitchTriggerBehavior() ==
        rev::spark::LimitSwitchConfig::Behavior::kStopMovingMotor);
  CHECK_THAT(actual.closedLoop.GetP(), Catch::Matchers::WithinAbs(0.25, 1e-6));

  common.SetIdleMode(devices::IdleMode::COAST);
  harness::WaitForConfigWrites();
  CHECK(actual.GetIdleMode() == rev::spark::SparkBaseConfig::IdleMode::kCoast);
  CHECK(actual.GetSmartCurrentLimit() == 37);

  config.base.gearRatio = 5.0;
  config.base.closedLoop.slot0.p = 0.5 * 5.0 * 12.0;
  motor.ApplyConfig(config);
  harness::WaitForConfigWrites();
  CHECK_THAT(actual.closedLoop.GetP(), Catch::Matchers::WithinAbs(0.5, 1e-6));
  CHECK(actual.GetSmartCurrentLimit() == 80);
  CHECK(actual.GetVoltageCompensationEnabled());
  CHECK_THAT(actual.GetVoltageCompensation(), Catch::Matchers::WithinAbs(12.0, 1e-6));

  CheckSimUnits(motor);

  config.base.gearRatio = 1.0;
  motor.ApplyConfig(config);
  harness::WaitForConfigWrites();
  CHECK_THAT(actual.closedLoop.GetP(), Catch::Matchers::WithinAbs(0.5 * 5.0, 1e-6));
  CheckSimUnits(motor);

  // A set signal period overrides the 20 ms default, and clearing it puts the default back.
  // Faults and warnings share a status frame, so both have to be slowed to see either slow down.
  config.base.signals.faultsPeriod = 100_ms;
  config.base.signals.warningsPeriod = 100_ms;
  motor.ApplyConfig(config);
  harness::WaitForConfigWrites();
  CHECK(actual.signals.GetFaultsPeriodMs() == 100);
  config.base.signals.faultsPeriod.reset();
  config.base.signals.warningsPeriod.reset();
  motor.ApplyConfig(config);
  harness::WaitForConfigWrites();
  CHECK(actual.signals.GetFaultsPeriodMs() == 20);
}

}  // namespace
