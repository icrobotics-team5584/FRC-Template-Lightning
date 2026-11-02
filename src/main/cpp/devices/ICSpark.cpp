#include "devices/ICSpark.h"

#include "utilities/replay/Replay.h"

#include <wpi/driverstation/RobotState.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/math.hpp>

#include <chrono>
#include <cmath>
#include <limits>
#include <rev/SparkFlex.h>
#include <rev/SparkMax.h>
#include <string>
#include <thread>
#include <utility>

namespace devices {

namespace {

using RevControlType = rev::spark::SparkLowLevel::ControlType;

rev::spark::SparkBaseConfig::IdleMode ToRevIdleMode(IdleMode mode) {
  return mode == IdleMode::BRAKE ? rev::spark::SparkBaseConfig::IdleMode::kBrake
                                 : rev::spark::SparkBaseConfig::IdleMode::kCoast;
}

// Convert reported current to torque current (to match what CTRE does).
// A real SPARK reports current as a magnitude with no sign. The torque a motor applies is
// positive when the applied voltage is above its back-EMF, and negative when below (eg when braking
// or lowering a load).
wpi::units::ampere_t CalculateTorqueCurrent(wpi::units::ampere_t outputCurrent,
  wpi::units::volt_t appliedVolts, wpi::units::radians_per_second_t motorVelocity,
  const wpi::math::DCMotor& motorModel) {
  const wpi::units::volt_t backEmf = motorVelocity / motorModel.Kv;
  // REV's sim gives a signed current, so we use abs to make it the same as a real SPARK.
  const wpi::units::ampere_t magnitude = wpi::units::math::abs(outputCurrent);
  return appliedVolts >= backEmf ? magnitude : -magnitude;
}

bool IsZero(const std::optional<double>& gain) {
  return gain.value_or(0.0) == 0.0;
}

// The gains both slot types have.
bool HasNoSharedGains(const auto& slot) {
  return IsZero(slot.p) && IsZero(slot.i) && IsZero(slot.d) && IsZero(slot.feedForward.kS) &&
         IsZero(slot.feedForward.kV) && IsZero(slot.feedForward.kA);
}

bool HasNoGains(const ICSparkConfig::ClosedLoop::VelocitySlot& slot) {
  return HasNoSharedGains(slot);
}

bool HasNoGains(const ICSparkConfig::ClosedLoop::PositionSlot& slot) {
  return HasNoSharedGains(slot) && IsZero(slot.feedForward.kG) && IsZero(slot.feedForward.kCos);
}

bool IsSlotEmpty(const ICSparkConfig::ClosedLoop& closedLoop, int slot) {
  switch (slot) {
    case 0:
      return HasNoGains(closedLoop.slot0);
    case 1:
      return HasNoGains(closedLoop.slot1);
    case 2:
      return HasNoGains(closedLoop.slot2);
    default:
      return HasNoGains(closedLoop.slot3);
  }
}

constexpr rev::spark::ClosedLoopSlot POSITION_REV_SLOT =
  static_cast<rev::spark::ClosedLoopSlot>(POSITION_SLOT);
constexpr rev::spark::ClosedLoopSlot VELOCITY_REV_SLOT =
  static_cast<rev::spark::ClosedLoopSlot>(VELOCITY_SLOT);

}  // namespace

ICSpark::ICSpark(std::string_view logPath, std::string_view deviceType, wpi::CANPort canPort,
  int canId, std::unique_ptr<rev::spark::SparkBase> spark, const wpi::math::DCMotor& motorModel,
  const ICSparkConfig& config, const SparkEncoderPort& encoderPort)
  : ICMotor(logPath, deviceType, canPort, canId),
    _spark(std::move(spark)),
    _motorModel(motorModel),
    _sim(_spark.get(), &_motorModel) {
  _sim.useDriverStationEnable();
  // Turns off REVLib's retries, because they would hold up every other device's writes. The config
  // writer retries a failed write instead.
  _spark->SetCANMaxRetries(0);
  _telemetryTable.Log("canPort", static_cast<int>(_canPort));
  _telemetryTable.Log("canId", _canId);
  AddTunables();
  ApplyConfig(config, encoderPort);
  // Runs after ApplyConfig, so each tunable starts from the config's value.
  _tunables.Publish(_logPath + "/tunable/");

  // Waits for the config, then for the first reading to arrive. REVLib has no way to wait for a
  // reading, so this checks every few milliseconds. Under replay, the report comes from the input
  // log file instead.
  if (!replay::IsActive()) {
    _configWriter.WaitUntilLanded(STARTUP_WAIT);
    const auto giveUpTime = std::chrono::steady_clock::now() + STARTUP_WAIT;
    while (!_spark->GetEncoder().GetPosition().IsValid() &&
           std::chrono::steady_clock::now() < giveUpTime) {
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
  }
  FillFirstReport();
}

ICSparkMax::ICSparkMax(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkMaxConfig& config, const wpi::math::DCMotor& motorModel)
  : ICSpark(logPath, "SparkMax", canPort, canId,
      std::make_unique<rev::spark::SparkMax>(
        canPort, canId, rev::spark::SparkLowLevel::MotorType::kBrushless),
      motorModel, config.base, config.alternateEncoder) {}

ICSparkFlex::ICSparkFlex(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkFlexConfig& config, const wpi::math::DCMotor& motorModel)
  : ICSpark(logPath, "SparkFlex", canPort, canId,
      std::make_unique<rev::spark::SparkFlex>(
        canPort, canId, rev::spark::SparkLowLevel::MotorType::kBrushless),
      motorModel, config.base, config.externalEncoder) {}

void ICSparkMax::ApplyConfig(const ICSparkMaxConfig& config) {
  ICSpark::ApplyConfig(config.base, config.alternateEncoder);
}

void ICSparkFlex::ApplyConfig(const ICSparkFlexConfig& config) {
  ICSpark::ApplyConfig(config.base, config.externalEncoder);
}

void ICSpark::UpdateReport() {
  const wpi::units::turn_t motorPosition{_spark->GetEncoder().GetPosition().Get()};
  const wpi::units::revolutions_per_minute_t motorVelocity{
    _spark->GetEncoder().GetVelocity().Get()};
  const wpi::units::volt_t appliedVolts{
    _spark->GetAppliedOutput().Get() * _spark->GetBusVoltage().Get()};

  _report = SparkReport{
    .common =
      {
        .position = motorPosition / _config.gearRatio,
        .velocity = motorVelocity / _config.gearRatio,
        .appliedVolts = appliedVolts,
        .torqueCurrent =
          CalculateTorqueCurrent(wpi::units::ampere_t{_spark->GetOutputCurrent().Get()},
            appliedVolts, motorVelocity, _motorModel),
        .temperature = wpi::units::celsius_t{_spark->GetMotorTemperature().Get()},
      },
    .faults = _spark->GetFaults().Get().rawBits,
    .warnings = _spark->GetWarnings().Get().rawBits,
  };

  // REVLib has no connection check. A getter whose status frame stopped arriving leaves a timeout
  // as the last error, so this checks the last error after every getter above has run.
  _report.common.isResponding = _spark->GetLastError() != rev::REVLibError::kTimeout;

  // The SPARK runs MAXMotion itself, so we read its progress rather than stepping it.
  // The whole report is assigned above, so these stay zero when nothing profiled is running.
  const rev::spark::SparkClosedLoopController& controller = _spark->GetClosedLoopController();
  const RevControlType type = controller.GetControlType();
  if (type == RevControlType::kMAXMotionPositionControl ||
      type == RevControlType::kMAXMotionVelocityControl) {
    _report.common.profilePositionTarget =
      wpi::units::turn_t{controller.GetMAXMotionSetpointPosition().Get()} / _config.gearRatio;
    _report.common.profileVelocityTarget =
      wpi::units::revolutions_per_minute_t{controller.GetMAXMotionSetpointVelocity().Get()} /
      _config.gearRatio;
  }
}

void ICSpark::ReplayReport() {
  _report = SparkReport::ReplayFrom(_logPath);
}

void ICSpark::UpdateLogs() {
  _telemetryTable.Log("report", _report);
  _telemetryTable.Log("intent", _intent);
  _telemetryTable.Log("locked", IsLocked());
  _configWriter.UpdateLogs();
  UpdateEmptySlotAlert(_intent.common, IsSlotEmpty(_config.closedLoop, _intent.common.slot));
}

void ICSpark::SetSetpoint(double setpoint, RevControlType type, rev::spark::ClosedLoopSlot slot,
  wpi::units::volt_t arbFeedForward) {
  if (IsLocked()) {
    Stop();
    return;
  }
  _intent = MakeIntent(setpoint, type, slot, arbFeedForward);

  double motorSetpoint = setpoint;
  if (type == RevControlType::kPosition || type == RevControlType::kMAXMotionPositionControl) {
    motorSetpoint = setpoint * _config.gearRatio;
  } else if (type == RevControlType::kVelocity ||
             type == RevControlType::kMAXMotionVelocityControl) {
    const wpi::units::revolutions_per_minute_t motorVelocity =
      wpi::units::turns_per_second_t{setpoint} * _config.gearRatio;
    motorSetpoint = motorVelocity.value();
  }
  _spark->GetClosedLoopController().SetSetpoint(motorSetpoint, type, slot, arbFeedForward.value());
}

void ICSpark::SetVoltage(wpi::units::volt_t volts) {
  SetSetpoint(volts.value(), RevControlType::kVoltage);
}

void ICSpark::SetDutyCycle(double dutyCycle) {
  SetSetpoint(dutyCycle, RevControlType::kDutyCycle);
}

// REV has no neutral control type. Zero output lets the configured idle mode take over.
void ICSpark::Stop() {
  _intent = {.common = {.controlType = ControlType::NEUTRAL}, .revControlType = "StopMotor"};
  _spark->StopMotor();
}

void ICSpark::SetPositionTarget(wpi::units::turn_t target, wpi::units::volt_t arbFeedForward) {
  SetSetpoint(target.value(), RevControlType::kPosition, POSITION_REV_SLOT, arbFeedForward);
}

void ICSpark::SetVelocityTarget(
  wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward) {
  SetSetpoint(target.value(), RevControlType::kVelocity, VELOCITY_REV_SLOT, arbFeedForward);
}

void ICSpark::SetProfiledPositionTarget(
  wpi::units::turn_t target, wpi::units::volt_t arbFeedForward) {
  SetSetpoint(
    target.value(), RevControlType::kMAXMotionPositionControl, POSITION_REV_SLOT, arbFeedForward);
}

void ICSpark::SetProfiledVelocityTarget(
  wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward) {
  SetSetpoint(
    target.value(), RevControlType::kMAXMotionVelocityControl, VELOCITY_REV_SLOT, arbFeedForward);
}

bool ICSpark::OnPosTarget(wpi::units::turn_t tolerance) const {
  bool isPositionControl = _intent.common.controlType == ControlType::POSITION_TARGET ||
                           _intent.common.controlType == ControlType::PROFILED_POSITION_TARGET;
  return isPositionControl &&
         wpi::units::math::abs(_report.common.position - _intent.common.positionTarget) < tolerance;
}

bool ICSpark::OnVelTarget(wpi::units::turns_per_second_t tolerance) const {
  bool isVelocityControl = _intent.common.controlType == ControlType::VELOCITY_TARGET ||
                           _intent.common.controlType == ControlType::PROFILED_VELOCITY_TARGET;
  return isVelocityControl &&
         wpi::units::math::abs(_report.common.velocity - _intent.common.velocityTarget) < tolerance;
}

void ICSpark::SetEncoderPosition(wpi::units::turn_t position) {
  _spark->GetEncoder().SetPosition((position * _config.gearRatio).value());
}

void ICSpark::ApplyConfig(const ICSparkConfig& config, const SparkEncoderPort& encoderPort) {
  // Checks the whole config before keeping any of it, so a rejected config changes nothing.
  CheckConversion(config);

  _config = config;
  FillIcDefaults(_config);
  FillLoggedRevDefaults(_config);
  _encoderPort = encoderPort;
  _tunables.CopyConfigIntoTunables();
  QueueConfigWrite(rev::ResetMode::kResetSafeParameters);
}

void ICSpark::QueueConfigWrite(rev::ResetMode resetMode) {
  LogConfig();
  // The whole config is converted every time, so a newer write that replaces a pending one loses
  // nothing. It's held in a shared_ptr because std::function has to be copyable.
  std::shared_ptr<rev::spark::SparkBaseConfig> revConfig = MakeRevConfig(_config, _encoderPort);

  _configWriter.Queue(
    [this, revConfig](bool reset) {
      // Runs later, on the config writer's thread.
      // REV advises saving to flash only during setup, as it holds up the SPARK's CAN traffic.
      const bool persist = wpi::RobotState::IsDisabled();
      return _spark->Configure(*revConfig,
               reset ? rev::ResetMode::kResetSafeParameters
                     : rev::ResetMode::kNoResetSafeParameters,
               persist ? rev::PersistMode::kPersistParameters
                       : rev::PersistMode::kNoPersistParameters) == rev::REVLibError::kOk;
    },
    resetMode == rev::ResetMode::kResetSafeParameters);
}

void ICSpark::SetIdleMode(IdleMode mode) {
  _config.idleMode = ToRevIdleMode(mode);
  QueueConfigWrite(rev::ResetMode::kNoResetSafeParameters);
  _tunables.CopyConfigIntoTunables();
}

void ICSpark::SetStatorCurrentLimit(wpi::units::ampere_t limit) {
  // REV takes whole amperes. Rounding down means the motor never exceeds the requested limit.
  const wpi::units::ampere_t wholeAmps = wpi::units::math::floor(limit);
  _config.smartCurrentLimit = {.stallLimit = wholeAmps, .freeLimit = wholeAmps};
  QueueConfigWrite(rev::ResetMode::kNoResetSafeParameters);
  _tunables.CopyConfigIntoTunables();
}

void ICSpark::SetSoftLimitsEnabled(bool enabled) {
  _config.softLimit.forwardSoftLimitEnabled = enabled;
  _config.softLimit.reverseSoftLimitEnabled = enabled;
  QueueConfigWrite(rev::ResetMode::kNoResetSafeParameters);
}

void ICSpark::LogConfig() {
  auto log = [this](std::string_view name, const auto& value) {
    _telemetryTable.Log("config/" + std::string(name), value);
  };
  auto logIfSet = [&](std::string_view name, const auto& field) {
    if (field) {
      log(name, *field);
    }
  };
  _tunables.Log(_telemetryTable, "config/");
  log("gearRatio", _config.gearRatio);
  log("voltageCompensation", _config.voltageCompensation);
  log("idleMode",
    std::string{
      _config.idleMode == rev::spark::SparkBaseConfig::IdleMode::kBrake ? "Brake" : "Coast"});
  logIfSet("inverted", _config.inverted);
  if (_config.smartCurrentLimit) {
    // Logs what the SPARK was given, which is rounded down because REV takes whole amperes.
    log("smartCurrentLimit/stallLimit",
      wpi::units::math::floor(_config.smartCurrentLimit->stallLimit));
    log(
      "smartCurrentLimit/freeLimit", wpi::units::math::floor(_config.smartCurrentLimit->freeLimit));
    log("smartCurrentLimit/limitRpm", _config.smartCurrentLimit->limitRpm);
  }
  logIfSet("softLimit/forwardSoftLimit", _config.softLimit.forwardSoftLimit);
  logIfSet("softLimit/forwardSoftLimitEnabled", _config.softLimit.forwardSoftLimitEnabled);
  logIfSet("softLimit/reverseSoftLimit", _config.softLimit.reverseSoftLimit);
  logIfSet("softLimit/reverseSoftLimitEnabled", _config.softLimit.reverseSoftLimitEnabled);
}

void ICSpark::AddTunables() {
  auto addSharedSlotFields = [this](const std::string& path, auto& slot) {
    _tunables.Add(path + "/p", slot.p);
    _tunables.Add(path + "/i", slot.i);
    _tunables.Add(path + "/d", slot.d);
    _tunables.Add(path + "/feedForward/kS", slot.feedForward.kS);
    _tunables.Add(path + "/feedForward/kV", slot.feedForward.kV);
    _tunables.Add(path + "/feedForward/kA", slot.feedForward.kA);
    _tunables.Add(path + "/maxMotion/maxAcceleration", slot.maxMotion.maxAcceleration);
  };
  auto addPositionSlot = [&](
                           const std::string& path, ICSparkConfig::ClosedLoop::PositionSlot& slot) {
    addSharedSlotFields(path, slot);
    _tunables.Add(path + "/feedForward/kG", slot.feedForward.kG);
    _tunables.Add(path + "/feedForward/kCos", slot.feedForward.kCos);
    _tunables.Add(path + "/maxMotion/cruiseVelocity", slot.maxMotion.cruiseVelocity);
  };
  addPositionSlot("closedLoop/slot0", _config.closedLoop.slot0);
  addSharedSlotFields("closedLoop/slot1", _config.closedLoop.slot1);
  addPositionSlot("closedLoop/slot2", _config.closedLoop.slot2);
  addSharedSlotFields("closedLoop/slot3", _config.closedLoop.slot3);

  _tunables.Add(
    "idleModeIsBrake",
    [this] { return _config.idleMode == rev::spark::SparkBaseConfig::IdleMode::kBrake; },
    [this](
      bool brake) { _config.idleMode = ToRevIdleMode(brake ? IdleMode::BRAKE : IdleMode::COAST); });
  // Sets the stall and free limits, as SetStatorCurrentLimit does.
  _tunables.Add(
    "smartCurrentLimit",
    [this] {
      return _config.smartCurrentLimit ? _config.smartCurrentLimit->stallLimit.value() : 0.0;
    },
    [this](double amps) {
      ICSparkConfig::SmartCurrentLimit limit =
        _config.smartCurrentLimit.value_or(ICSparkConfig::SmartCurrentLimit{});
      limit.stallLimit = wpi::units::ampere_t{amps};
      limit.freeLimit = wpi::units::ampere_t{amps};
      _config.smartCurrentLimit = limit;
    });
}

void ICSpark::ApplyTunes() {
  if (_tunables.CopyTunesIntoConfig()) {
    QueueConfigWrite(rev::ResetMode::kNoResetSafeParameters);
  }
}

wpi::units::volt_t ICSpark::GetSimVoltage() {
  return wpi::units::volt_t{_sim.GetAppliedOutput() * _sim.GetBusVoltage()};
}

void ICSpark::IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) {
  // Called once per 20 ms robot loop.
  wpi::units::second_t dt = 20_ms;
  wpi::units::revolutions_per_minute_t rpm = velocity * _config.gearRatio;
  _sim.iterate(rpm.value(), 12.0, dt.value());
  // REV's sim calculates its position from velocity, which drifts away from the physics plant.
  // We want them to match, so overwrite the sim's position with the plant's.
  _sim.SetPosition((position * _config.gearRatio).value());
}

// dynamic_cast to void* points at the whole SparkMax or SparkFlex object, so As<T>() can cast it to
// the right type.
void* ICSpark::Raw() {
  return dynamic_cast<void*>(_spark.get());
}

wpi::units::turn_t ICSpark::GetPosition() const {
  return _report.common.position;
}
wpi::units::turns_per_second_t ICSpark::GetVelocity() const {
  return _report.common.velocity;
}
wpi::units::volt_t ICSpark::GetAppliedVoltage() const {
  return _report.common.appliedVolts;
}
wpi::units::ampere_t ICSpark::GetTorqueCurrent() const {
  return _report.common.torqueCurrent;
}
wpi::units::celsius_t ICSpark::GetTemperature() const {
  return _report.common.temperature;
}

}  // namespace devices
