#include "utilities/ICSpark.h"

#include "utilities/Dashboard.h"

#include <wpi/framework/RobotBase.hpp>
#include <wpi/simulation/RoboRioSim.hpp>
#include <wpi/system/RobotController.hpp>
#include <wpi/units/voltage.hpp>
#include <wpi/util/MathExtras.hpp>

#include <cstdlib>
#include <iostream>
#include <rev/ClosedLoopTypes.h>

ICSpark::ICSpark(rev::spark::SparkBase* spark, rev::spark::SparkRelativeEncoder& inbuiltEncoder,
  rev::spark::SparkBaseConfigAccessor& configAccessor)
  : _spark(spark),
    _configAccessor(configAccessor),
    _encoder(inbuiltEncoder),
    _simSpark(spark, &_vortexModel) {}

void ICSpark::LogTo(wpi::telemetry::TelemetryTable& table) const {
  table.Log("Position (tr)", GetPosition().value());
  table.Log("Velocity (rpm)", GetVelocity().value());
  table.Log("Duty Cycle", GetDutyCycle());
  table.Log("Voltage (V)", GetMotorVoltage().value());
  table.Log("Current (A)", GetStatorCurrent().value());
  table.Log("Temperature (C)", GetTemperature().value());
  table.Log("Position Target (tr)", _positionTarget.value());
  table.Log("Velocity Target (rpm)", _velocityTarget.value());
  table.Log("Profile Position Target (tr)", _latestMotionTarget.position.value());
  table.Log("Profile Velocity Target (rpm)",
    _latestMotionTarget.velocity.convert<wpi::units::revolutions_per_minute>().value());
  table.Log("Gains/FB P", _cacheFeedbackP);
  table.Log("Gains/FB I", _cacheFeedbackI);
  table.Log("Gains/FB D", _cacheFeedbackD);
}

rev::REVLibError ICSpark::Configure(rev::spark::SparkBaseConfig& config, rev::ResetMode resetMode,
  rev::PersistMode persistMode, bool async) {
  rev::REVLibError error;
  if (async) {
    error = _spark->ConfigureAsync(config, resetMode, persistMode);
  } else {
    error = _spark->Configure(config, resetMode, persistMode);
    if (error != rev::REVLibError::kOk) {
      _configErrorAlert.SetText("CONFIGURATION ERROR in Spark controller ID" +
                                std::to_string(_spark->GetDeviceId()) + ": RevLibError ID " +
                                std::to_string(int(error)));
      _configErrorAlert.Set(true);
    }
  }
  // RefreshConfigCache(); // TODO: ConfigAccessor seems to be causing segfault, fix.
  return error;
}

rev::REVLibError ICSpark::AdjustConfig(rev::spark::SparkBaseConfig& config) {
  return Configure(
    config, rev::ResetMode::kNoResetSafeParameters, rev::PersistMode::kPersistParameters);
};

rev::REVLibError ICSpark::AdjustConfigNoPersist(rev::spark::SparkBaseConfig& config) {
  return Configure(
    config, rev::ResetMode::kNoResetSafeParameters, rev::PersistMode::kNoPersistParameters);
};

rev::REVLibError ICSpark::OverwriteConfig(rev::spark::SparkBaseConfig& config) {
  return Configure(
    config, rev::ResetMode::kResetSafeParameters, rev::PersistMode::kPersistParameters);
};

void ICSpark::SetPosition(wpi::units::turn_t position) {
  _encoder.SetPosition(position.value());
}

void ICSpark::SetPositionTarget(
  wpi::units::turn_t target, wpi::units::volt_t arbFeedForward, rev::spark::ClosedLoopSlot slot) {
  _positionTarget = target;
  _velocityTarget = wpi::units::revolutions_per_minute_t{0};
  _arbFeedForward = arbFeedForward;
  _latestMotionTarget = {0_tr, 0_rpm};
  _controlType = ControlType::POSITION;

  _sparkPidController.SetSetpoint(target.value(), rev::spark::SparkLowLevel::ControlType::kPosition,
    slot, _arbFeedForward.value() + CalculateFeedforward(_positionTarget, 0_tps).value());
}

void ICSpark::SetMaxMotionTarget(
  wpi::units::turn_t target, wpi::units::volt_t arbFeedForward, rev::spark::ClosedLoopSlot slot) {
  _positionTarget = target;
  _velocityTarget = wpi::units::revolutions_per_minute_t{0};
  _arbFeedForward = arbFeedForward;
  _controlType = ControlType::MAX_MOTION;
  _latestMotionTarget = {
    wpi::units::turn_t{_sparkPidController.GetMAXMotionSetpointPosition().Get()},
    wpi::units::revolutions_per_minute_t{_sparkPidController.GetMAXMotionSetpointVelocity().Get()}};

  _sparkPidController.SetSetpoint(target.value(),
    rev::spark::SparkLowLevel::ControlType::kMAXMotionPositionControl, slot,
    _arbFeedForward.value());
}

void ICSpark::SetMotionProfileTarget(
  wpi::units::turn_t target, wpi::units::volt_t arbFeedForward, rev::spark::ClosedLoopSlot slot) {
  _positionTarget = target;
  _velocityTarget = wpi::units::revolutions_per_minute_t{0};
  _arbFeedForward = arbFeedForward;
  _latestMotionTarget = {GetPosition(), GetVelocity()};
  _controlType = ControlType::MOTION_PROFILE;

  UpdateMotionProfile();
}

void ICSpark::SetVelocityTarget(wpi::units::revolutions_per_minute_t target,
  wpi::units::volt_t arbFeedForward, rev::spark::ClosedLoopSlot slot) {
  _velocityTarget = target;
  _positionTarget = wpi::units::turn_t{0};
  _arbFeedForward = arbFeedForward;
  _latestMotionTarget = {0_tr, 0_rpm};
  _controlType = ControlType::VELOCITY;

  _sparkPidController.SetSetpoint(target.value(), rev::spark::SparkLowLevel::ControlType::kVelocity,
    slot, _arbFeedForward.value() + CalculateFeedforward(0_tr, _velocityTarget).value());
}

void ICSpark::SetDutyCycle(double speed) {
  _velocityTarget = wpi::units::revolutions_per_minute_t{0};
  _positionTarget = wpi::units::turn_t{0};
  _arbFeedForward = 0_V;
  _latestMotionTarget = {0_tr, 0_rpm};
  _controlType = ControlType::DUTY_CYCLE;

  _sparkPidController.SetSetpoint(speed, rev::spark::SparkLowLevel::ControlType::kDutyCycle);
}

void ICSpark::SetVoltage(wpi::units::volt_t output) {
  _velocityTarget = wpi::units::turns_per_second_t{0};
  _positionTarget = wpi::units::turn_t{0};
  _arbFeedForward = 0_V;
  _latestMotionTarget = {0_tr, 0_rpm};
  _controlType = ControlType::VOLTAGE;

  _sparkPidController.SetSetpoint(output.value(), rev::spark::SparkLowLevel::ControlType::kVoltage);
}

void ICSpark::UpdateMotionProfile(wpi::units::second_t loopTime) {
  if (GetControlType() == ControlType::MOTION_PROFILE) {
    // In motion profile mode, we use the prev target state as the "current state"
    // and the sparkPIDController uses the next target state as its goal.
    auto prevVelTarget = _latestMotionTarget.velocity;
    _latestMotionTarget =
      _motionProfile.Calculate(loopTime, _latestMotionTarget, {_positionTarget, 0_rpm});
    auto accelTarget = (_latestMotionTarget.velocity - prevVelTarget) / loopTime;
    auto modelFeedForward =
      CalculateFeedforward(_latestMotionTarget.position, _latestMotionTarget.velocity, accelTarget);
    _sparkPidController.SetSetpoint(_latestMotionTarget.position.value(), GetREVControlType(),
      _sparkPidController.GetSelectedSlot().Get(),
      modelFeedForward.value() + _arbFeedForward.value());
  } else if (GetControlType() == ControlType::MAX_MOTION) {
    // The built-in spark logic takes care of max motion.
    // just set the motion target to whatever max moton says for logging.
    _latestMotionTarget = {
      wpi::units::turn_t{_sparkPidController.GetMAXMotionSetpointPosition().Get()},
      wpi::units::revolutions_per_minute_t{
        _sparkPidController.GetMAXMotionSetpointVelocity().Get()}};
  }
}

wpi::units::volt_t ICSpark::CalculateFeedforward(wpi::units::turn_t pos,
  wpi::units::revolutions_per_minute_t vel, wpi::units::revolutions_per_minute_per_second_t accel) {
  auto kS = _cacheFeedforwardStaticFriction;
  auto kLG = _cacheFeedforwardLinearGravity;
  auto kRG = _cacheFeedforwardRotationalGravity;
  auto kV = _cacheFeedforwardVelocity;
  auto kA = _cacheFeedforwardAcceleration;

  return kS * wpi::util::sgn(vel) + kLG + kRG * wpi::units::math::cos(pos) + kV * vel + kA * accel;
}

rev::spark::SparkLowLevel::ControlType ICSpark::GetREVControlType() {
  auto controlType = GetControlType();
  if (controlType == ControlType::MOTION_PROFILE) {
    return rev::spark::SparkLowLevel::ControlType::kPosition;
  }
  return (rev::spark::SparkLowLevel::ControlType)controlType;
}

void ICSpark::TuneMotionMaxVel(wpi::units::revolutions_per_minute_t maxVelocity) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.maxMotion.CruiseVelocity(
    maxVelocity.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneMotionMaxAccel(wpi::units::revolutions_per_minute_per_second_t maxAcceleration) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.maxMotion.MaxAcceleration(
    maxAcceleration.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedbackProportional(double P) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.P(P, _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedbackIntegral(double I) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.I(I, _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedbackDerivative(double D) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.D(D, _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardStaticFriction(wpi::units::volt_t S) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kS(S.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardLinearGravity(wpi::units::volt_t linearG) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kG(linearG.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardRotationalGravity(wpi::units::volt_t rotationalG) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kCos(
    rotationalG.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardVelocity(VoltsPerRpm V) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kV(V.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardAcceleration(VoltsPerRpmPerS A) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kA(A.value(), _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::TuneFeedforwardCosineRatio(double ratio) {
  rev::spark::SparkBaseConfig config;
  config.closedLoop.feedForward.kCosRatio(ratio, _sparkPidController.GetSelectedSlot().Get());
  AdjustConfigNoPersist(config);
}

void ICSpark::RefreshConfigCache() {
  _cacheFeedbackP = _configAccessor.closedLoop.GetP(_sparkPidController.GetSelectedSlot().Get());
  _cacheFeedbackI = _configAccessor.closedLoop.GetI(_sparkPidController.GetSelectedSlot().Get());
  _cacheFeedbackD = _configAccessor.closedLoop.GetD(_sparkPidController.GetSelectedSlot().Get());
  _cacheFeedforwardStaticFriction = wpi::units::volt_t{
    _configAccessor.closedLoop.feedForward.getkS(_sparkPidController.GetSelectedSlot().Get())};
  _cacheFeedforwardLinearGravity = wpi::units::volt_t{
    _configAccessor.closedLoop.feedForward.getkG(_sparkPidController.GetSelectedSlot().Get())};
  _cacheFeedforwardRotationalGravity = wpi::units::volt_t{
    _configAccessor.closedLoop.feedForward.getkCos(_sparkPidController.GetSelectedSlot().Get())};
  _cacheFeedforwardVelocity = VoltsPerRpm{
    _configAccessor.closedLoop.feedForward.getkV(_sparkPidController.GetSelectedSlot().Get())};
  _cacheFeedforwardAcceleration = VoltsPerRpmPerS{
    _configAccessor.closedLoop.feedForward.getkA(_sparkPidController.GetSelectedSlot().Get())};
  _cacheFeedforwardCosineRatio = _configAccessor.closedLoop.feedForward.getkCosRatio(
    _sparkPidController.GetSelectedSlot().Get());
  _cacheMotionMaxVelocity =
    wpi::units::revolutions_per_minute_t{_configAccessor.closedLoop.maxMotion.GetCruiseVelocity(
      _sparkPidController.GetSelectedSlot().Get())};
  _cacheMotionMaxAcceleration = wpi::units::revolutions_per_minute_per_second_t{
    _configAccessor.closedLoop.maxMotion.GetMaxAcceleration(
      _sparkPidController.GetSelectedSlot().Get())};

  // Update motion profile constraints
  _motionProfile = wpi::math::TrapezoidProfile<wpi::units::turns>(
    {_cacheMotionMaxVelocity, _cacheMotionMaxAcceleration});
}

wpi::units::revolutions_per_minute_t ICSpark::GetVelocity() const {
  return wpi::units::revolutions_per_minute_t{_encoder.GetVelocity()};
}

wpi::units::turn_t ICSpark::GetPosition() const {
  if constexpr (wpi::RobotBase::IsSimulation()) {
    return wpi::units::turn_t{_simSpark.GetPosition()};
  }
  return wpi::units::turn_t{_encoder.GetPosition()};
}

double ICSpark::GetDutyCycle() const {
  if constexpr (wpi::RobotBase::IsSimulation()) {
    return _simSpark.GetAppliedOutput();
  } else {
    return _spark->GetAppliedOutput().Get();
  }
}

wpi::units::volt_t ICSpark::GetMotorVoltage() const {
  if constexpr (wpi::RobotBase::IsSimulation()) {
    return CalcSimVoltage();
  } else {
    return _spark->GetAppliedOutput().Get() * _spark->GetBusVoltage().Get() * 1_V;
  }
}

wpi::units::ampere_t ICSpark::GetStatorCurrent() const {
  return _spark->GetOutputCurrent().Get() * 1_A;
}

wpi::units::celsius_t ICSpark::GetTemperature() const {
  return _spark->GetMotorTemperature().Get() * 1_degC;
}

wpi::units::volt_t ICSpark::CalcSimVoltage() const {
  return _simSpark.GetAppliedOutput() * wpi::RobotController::GetBatteryVoltage();
}

void ICSpark::IterateSim(
  wpi::units::revolutions_per_minute_t velocity, std::optional<wpi::units::turn_t> position) {
  const wpi::units::second_t dt = 20_ms;
  const wpi::units::volt_t batteryVoltage = wpi::sim::RoboRioSim::GetVInVoltage();
  _simSpark.iterate(velocity.value(), batteryVoltage.value(), dt.value());

  // REV's spark sim can work without explicitly telling it the positon of the mechanism,
  // but we find that it falls out of sync with the physics model if we don't set it.
  if (position.has_value()) {
    _simSpark.SetPosition(position->value());
  }
}

bool ICSpark::InMotionMode() {
  return GetControlType() == ControlType::MOTION_PROFILE ||
         GetControlType() == ControlType::MAX_MOTION;
}

ICSpark::MPState ICSpark::CalcNextMotionTarget(
  MPState current, wpi::units::turn_t goalPosition, wpi::units::second_t lookahead) {
  return _motionProfile.Calculate(lookahead, current, {goalPosition, 0_rpm});
}

void ICSpark::CheckAlerts() {
  // Temperature alert logic
  if (GetTemperature() > 70_degC) {
    if (!_temperatureAlert.Get()) {
      _temperatureAlert.SetText(
        "TEMPERATURE TOO HIGH in Spark controller ID" + std::to_string(_spark->GetDeviceId()));
      _temperatureAlert.Set(true);
    }
  } else if (_temperatureAlert.Get()) {
    _temperatureAlert.Set(false);
  }

  // Current alert timing logic
  if (GetStatorCurrent() > 80_A) {
    _currentAlertTimer.Start();
  } else if (_currentAlertTimer.IsRunning()) {
    _currentAlertTimer.Stop();
    _currentAlertTimer.Reset();
  }

  // Current alert display logic
  if (_currentAlertTimer.Get() > 2_s) {
    if (!_currentAlert.Get()) {
      _currentAlert.SetText(
        "CURRENT TOO HIGH in Spark controller ID" + std::to_string(_spark->GetDeviceId()));
      _currentAlert.Set(true);
    }
  } else if (_currentAlert.Get()) {
    _currentAlert.Set(false);
  }
}
