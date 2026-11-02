#include "devices/ICTalonFX.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/frequency.hpp>
#include <wpi/units/math.hpp>

#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/MotionMagicVelocityVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <ctre/phoenix6/core/CoreTalonFX.hpp>
#include <string>

namespace devices {

namespace {

// Points Phoenix's sim state the same way as the motor's inversion, so the sim voltage, position
// and velocity are in the mechanism's direction.
ctre::phoenix6::sim::TalonFXSimState& GetOrientedSimState(
  ctre::phoenix6::hardware::core::CoreTalonFX& talon,
  const ctre::phoenix6::configs::MotorOutputConfigs& motorOutput) {
  ctre::phoenix6::sim::TalonFXSimState& sim = talon.GetSimState();
  sim.Orientation =
    motorOutput.Inverted == ctre::phoenix6::signals::InvertedValue::Clockwise_Positive
      ? ctre::phoenix6::sim::ChassisReference::Clockwise_Positive
      : ctre::phoenix6::sim::ChassisReference::CounterClockwise_Positive;
  return sim;
}

// Does this control mode use a motion profile?
bool IsProfiling(const ctre::phoenix6::signals::ControlModeValue& mode) {
  using CM = ctre::phoenix6::signals::ControlModeValue;
  switch (mode.value) {
    // Motion Magic and Motion Magic Expo differ in the profile's shape, not in whether there
    // is one.
    case CM::MotionMagicDutyCycle:
    case CM::MotionMagicDutyCycleFOC:
    case CM::MotionMagicVoltage:
    case CM::MotionMagicVoltageFOC:
    case CM::MotionMagicTorqueCurrentFOC:
    case CM::MotionMagicExpoDutyCycle:
    case CM::MotionMagicExpoDutyCycleFOC:
    case CM::MotionMagicExpoVoltage:
    case CM::MotionMagicExpoVoltageFOC:
    case CM::MotionMagicExpoTorqueCurrentFOC:
    case CM::MotionMagicVelocityDutyCycle:
    case CM::MotionMagicVelocityDutyCycleFOC:
    case CM::MotionMagicVelocityVoltage:
    case CM::MotionMagicVelocityVoltageFOC:
    case CM::MotionMagicVelocityTorqueCurrentFOC:
      return true;
    default:
      return false;
  }
}

bool HasNoGains(const auto& slot) {
  return slot.kP.value() == 0 && slot.kI.value() == 0 && slot.kD.value() == 0 &&
         slot.kS.value() == 0 && slot.kV.value() == 0 && slot.kA.value() == 0 &&
         slot.kG.value() == 0;
}

bool IsSlotEmpty(const ctre::phoenix6::configs::TalonFXConfiguration& config, int slot) {
  switch (slot) {
    case 0:
      return HasNoGains(config.Slot0);
    case 1:
      return HasNoGains(config.Slot1);
    default:
      return HasNoGains(config.Slot2);
  }
}

}  // namespace

ICTalonFX::ICTalonFX(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::TalonFXConfiguration& config)
  : ICMotor(logPath, "TalonFX", canPort, canId), _talon(canId, ctre::phoenix6::CANBus{canPort}) {
  AddTunables();
  ApplyConfig(config);

  // Speed up some status signals we care about
  ctre::phoenix6::BaseStatusSignal::SetUpdateFrequencyForAll(50_Hz, _torqueCurrent, _supplyCurrent,
    _deviceTemp, _controlMode, _closedLoopReference, _closedLoopReferenceSlope, _closedLoopError,
    _faultField);

  _telemetryTable.Log("canPort", static_cast<int>(_canPort));
  _telemetryTable.Log("canId", _canId);

  _tunables.Publish(_logPath + "/tunable/");

  // Waits for the config, then for readings sent after it, so the first report is in the
  // configured units. Under replay, the report comes from the input log file instead.
  if (!replay::IsActive()) {
    _configWriter.WaitUntilLanded(STARTUP_WAIT);
    ctre::phoenix6::BaseStatusSignal::WaitForAll(
      wpi::units::millisecond_t{static_cast<double>(STARTUP_WAIT.count())}, _signals);
  }
  FillFirstReport();
}

ICTalonFX::~ICTalonFX() {
  // The Talon keeps following its last request after this object is destroyed. Stopping it here
  // means a new ICTalonFX on the same CAN ID won't carry on from that request, eg part way through
  // a profile.
  _talon.SetControl(ctre::phoenix6::controls::NeutralOut{});
}

void ICTalonFX::UpdateReport() {
  const ctre::phoenix6::signals::ControlModeValue mode = _controlMode.GetValue();

  _report = TalonFXReport{
    .common =
      {
        .isResponding = ctre::phoenix6::BaseStatusSignal::IsAllGood(_signals),
        .position = _position.GetValue(),
        .velocity = _velocity.GetValue(),
        .appliedVolts = _motorVoltage.GetValue(),
        .torqueCurrent = _torqueCurrent.GetValue(),
        .temperature = _deviceTemp.GetValue(),
      },
    .supplyCurrent = _supplyCurrent.GetValue(),
    .phoenixControlMode = std::string{mode.ToString()},
    .closedLoopReference = _closedLoopReference.GetValue(),
    .closedLoopError = _closedLoopError.GetValue(),
    .faultField = _faultField.GetValue(),
  };

  // The Talon runs the profile itself, so we read its progress rather than stepping it.
  // The whole report is assigned above, so these stay zero when nothing profiled is running.
  if (IsProfiling(mode)) {
    _report.common.profilePositionTarget = wpi::units::turn_t{_closedLoopReference.GetValue()};
    _report.common.profileVelocityTarget =
      wpi::units::turns_per_second_t{_closedLoopReferenceSlope.GetValue()};
  }
}

void ICTalonFX::ReplayReport() {
  _report = TalonFXReport::ReplayFrom(_logPath);
}

void ICTalonFX::UpdateLogs() {
  _telemetryTable.Log("report", _report);
  _telemetryTable.Log("intent", _intent);
  _telemetryTable.Log("locked", IsLocked());
  _configWriter.UpdateLogs();
  UpdateEmptySlotAlert(_intent.common, IsSlotEmpty(_config, _intent.common.slot));
}

void ICTalonFX::SetVoltage(wpi::units::volt_t volts) {
  SetControl(ctre::phoenix6::controls::VoltageOut{volts}.WithEnableFOC(true));
}

void ICTalonFX::SetDutyCycle(double dutyCycle) {
  SetControl(ctre::phoenix6::controls::DutyCycleOut{dutyCycle}.WithEnableFOC(true));
}

void ICTalonFX::Stop() {
  SetControl(ctre::phoenix6::controls::NeutralOut{});
}

void ICTalonFX::SetPositionTarget(wpi::units::turn_t target, wpi::units::volt_t arbFeedForward) {
  SetControl(ctre::phoenix6::controls::PositionVoltage{target}
      .WithSlot(POSITION_SLOT)
      .WithFeedForward(arbFeedForward)
      .WithEnableFOC(true));
}

void ICTalonFX::SetVelocityTarget(
  wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward) {
  SetControl(ctre::phoenix6::controls::VelocityVoltage{target}
      .WithSlot(VELOCITY_SLOT)
      .WithFeedForward(arbFeedForward)
      .WithEnableFOC(true));
}

void ICTalonFX::SetProfiledPositionTarget(
  wpi::units::turn_t target, wpi::units::volt_t arbFeedForward) {
  SetControl(ctre::phoenix6::controls::MotionMagicVoltage{target}
      .WithSlot(POSITION_SLOT)
      .WithFeedForward(arbFeedForward)
      .WithEnableFOC(true));
}

void ICTalonFX::SetProfiledVelocityTarget(
  wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward) {
  SetControl(ctre::phoenix6::controls::MotionMagicVelocityVoltage{target}
      .WithSlot(VELOCITY_SLOT)
      .WithFeedForward(arbFeedForward)
      .WithEnableFOC(true));
}

bool ICTalonFX::OnPosTarget(wpi::units::turn_t tolerance) const {
  bool isPositionControl = _intent.common.controlType == ControlType::POSITION_TARGET ||
                           _intent.common.controlType == ControlType::PROFILED_POSITION_TARGET;
  return isPositionControl &&
         wpi::units::math::abs(_report.common.position - _intent.common.positionTarget) < tolerance;
}

bool ICTalonFX::OnVelTarget(wpi::units::turns_per_second_t tolerance) const {
  bool isVelocityControl = _intent.common.controlType == ControlType::VELOCITY_TARGET ||
                           _intent.common.controlType == ControlType::PROFILED_VELOCITY_TARGET;
  return isVelocityControl &&
         wpi::units::math::abs(_report.common.velocity - _intent.common.velocityTarget) < tolerance;
}

void ICTalonFX::SetEncoderPosition(wpi::units::turn_t position) {
  _talon.SetPosition(position);
}

void ICTalonFX::ApplyConfig(const ctre::phoenix6::configs::TalonFXConfiguration& config) {
  _config = config;
  _tunables.CopyConfigIntoTunables();
  QueueConfigWrite();
}

void ICTalonFX::SetIdleMode(IdleMode mode) {
  _config.MotorOutput.NeutralMode = mode == IdleMode::BRAKE
                                      ? ctre::phoenix6::signals::NeutralModeValue::Brake
                                      : ctre::phoenix6::signals::NeutralModeValue::Coast;
  // TalonFX::ConfigNeutralMode is the usual way, but it blocks the robot loop on CAN.
  QueueConfigWrite();
  _tunables.CopyConfigIntoTunables();
}

void ICTalonFX::SetStatorCurrentLimit(wpi::units::ampere_t limit) {
  _config.CurrentLimits.StatorCurrentLimitEnable = true;
  _config.CurrentLimits.StatorCurrentLimit = limit;
  QueueConfigWrite();
  _tunables.CopyConfigIntoTunables();
}

void ICTalonFX::SetSoftLimitsEnabled(bool enabled) {
  _config.SoftwareLimitSwitch.ForwardSoftLimitEnable = enabled;
  _config.SoftwareLimitSwitch.ReverseSoftLimitEnable = enabled;
  QueueConfigWrite();
}

void ICTalonFX::QueueConfigWrite() {
  LogConfig();
  // Talons don't have the concept of a "reset" for config writes, so we ignore the reset argument
  _configWriter.Queue([this, config = _config](
                        bool /*reset*/) { return _talon.GetConfigurator().Apply(config).IsOK(); });
}

void ICTalonFX::AddTunables() {
  auto addSlot = [this](const std::string& path, auto& slot) {
    _tunables.Add(path + "/kP", slot.kP);
    _tunables.Add(path + "/kI", slot.kI);
    _tunables.Add(path + "/kD", slot.kD);
    _tunables.Add(path + "/kS", slot.kS);
    _tunables.Add(path + "/kV", slot.kV);
    _tunables.Add(path + "/kA", slot.kA);
    _tunables.Add(path + "/kG", slot.kG);
  };
  addSlot("Slot0", _config.Slot0);
  addSlot("Slot1", _config.Slot1);
  addSlot("Slot2", _config.Slot2);
  _tunables.Add(
    "MotionMagic/MotionMagicCruiseVelocity", _config.MotionMagic.MotionMagicCruiseVelocity);
  _tunables.Add("MotionMagic/MotionMagicAcceleration", _config.MotionMagic.MotionMagicAcceleration);

  _tunables.Add(
    "MotorOutput/NeutralModeIsBrake",
    [this] {
      return _config.MotorOutput.NeutralMode == ctre::phoenix6::signals::NeutralModeValue::Brake;
    },
    [this](bool brake) {
      _config.MotorOutput.NeutralMode = brake ? ctre::phoenix6::signals::NeutralModeValue::Brake
                                              : ctre::phoenix6::signals::NeutralModeValue::Coast;
    });
  _tunables.Add("CurrentLimits/StatorCurrentLimit", _config.CurrentLimits.StatorCurrentLimit);
  _tunables.Add(
    "CurrentLimits/StatorCurrentLimitEnable", _config.CurrentLimits.StatorCurrentLimitEnable);
}

void ICTalonFX::LogConfig() {
  auto log = [this](std::string_view name, const auto& value) {
    _telemetryTable.Log("config/" + std::string(name), value);
  };
  _tunables.Log(_telemetryTable, "config/");

  const auto& motorOutput = _config.MotorOutput;
  log("MotorOutput/Inverted", std::string{motorOutput.Inverted.ToString()});
  log("MotorOutput/NeutralMode", std::string{motorOutput.NeutralMode.ToString()});
  const auto& currentLimits = _config.CurrentLimits;
  log("CurrentLimits/SupplyCurrentLimit", currentLimits.SupplyCurrentLimit);
  log("CurrentLimits/SupplyCurrentLimitEnable", currentLimits.SupplyCurrentLimitEnable);
  log("Feedback/SensorToMechanismRatio", _config.Feedback.SensorToMechanismRatio);
  const auto& softLimits = _config.SoftwareLimitSwitch;
  log("SoftwareLimitSwitch/ForwardSoftLimitEnable", softLimits.ForwardSoftLimitEnable);
  log("SoftwareLimitSwitch/ForwardSoftLimitThreshold", softLimits.ForwardSoftLimitThreshold);
  log("SoftwareLimitSwitch/ReverseSoftLimitEnable", softLimits.ReverseSoftLimitEnable);
  log("SoftwareLimitSwitch/ReverseSoftLimitThreshold", softLimits.ReverseSoftLimitThreshold);
}

void ICTalonFX::ApplyTunes() {
  if (_tunables.CopyTunesIntoConfig()) {
    QueueConfigWrite();
  }
}

wpi::units::volt_t ICTalonFX::GetSimVoltage() {
  return GetOrientedSimState(_talon, _config.MotorOutput).GetMotorVoltage();
}

void ICTalonFX::IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) {
  ctre::phoenix6::sim::TalonFXSimState& sim = GetOrientedSimState(_talon, _config.MotorOutput);
  sim.SetSupplyVoltage(12_V);
  // Phoenix's sim state wants raw rotor units, but the values passed in are mechanism units.
  const double gearRatio = _config.Feedback.SensorToMechanismRatio;
  sim.SetRotorVelocity(velocity * gearRatio);
  sim.SetRawRotorPosition(position * gearRatio);
}

std::span<ctre::phoenix6::BaseStatusSignal* const> ICTalonFX::GetPhoenixSignals() const {
  return _signals;
}

void* ICTalonFX::Raw() {
  return &_talon;
}

wpi::units::turn_t ICTalonFX::GetPosition() const {
  return _report.common.position;
}
wpi::units::turns_per_second_t ICTalonFX::GetVelocity() const {
  return _report.common.velocity;
}
wpi::units::volt_t ICTalonFX::GetAppliedVoltage() const {
  return _report.common.appliedVolts;
}
wpi::units::ampere_t ICTalonFX::GetTorqueCurrent() const {
  return _report.common.torqueCurrent;
}
wpi::units::ampere_t ICTalonFX::GetSupplyCurrent() const {
  return _report.supplyCurrent;
}
wpi::units::celsius_t ICTalonFX::GetTemperature() const {
  return _report.common.temperature;
}

}  // namespace devices
