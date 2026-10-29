#include "utilities/Logger.h"

#include "utilities/Dashboard.h"

#include <wpi/math/kinematics/struct/SwerveModuleVelocityStruct.hpp>
#include <wpi/nt/StructArrayTopic.hpp>

#include <map>

namespace logger {
std::map<std::string, wpi::nt::StructArrayPublisher<wpi::math::SwerveModuleVelocity>>
  swerveModuleVelocityPublishers;

void LogFalcon(const std::string& name, ctre::phoenix6::hardware::TalonFX& talonFX) {
  Log(name + "/Voltage", talonFX.GetMotorVoltage());
  Log(name + "/StatorCurrent", talonFX.GetStatorCurrent());
  Log(name + "/SupplyCurrent", talonFX.GetSupplyCurrent());
  Log(name + "/Position", talonFX.GetPosition());
  Log(name + "/Temperature", talonFX.GetDeviceTemp());
  Log(name + "/TrueVelocity", talonFX.GetVelocity());
  Log(name + "/Target", talonFX.GetClosedLoopReference());
}

void Log(std::string_view keyName, const wpi::telemetry::TelemetryLoggable* data) {
  dashboard::PutData(keyName, data);
}

void Log(std::string_view keyName, double value) {
  dashboard::PutNumber(keyName, value);
}

void Log(std::string_view keyName, int value) {
  dashboard::PutNumber(keyName, value);
}

void Log(std::string_view keyName, ctre::phoenix6::StatusSignal<double>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(std::string_view keyName, bool value) {
  dashboard::PutBoolean(keyName, value);
}

void Log(std::string_view keyName, std::string_view value) {
  dashboard::PutString(keyName, value);
}

void Log(std::string_view keyName, wpi::Alliance value) {
  Log(keyName, value == wpi::Alliance::RED ? "Red" : "Blue");
}

void Log(std::string_view keyName, wpi::util::array<wpi::math::SwerveModuleVelocity, 4> value) {
  std::string fullKeyName = "SmartDashboard/" + std::string(keyName);
  auto [it, inserted] = swerveModuleVelocityPublishers.try_emplace(
    std::string(fullKeyName), wpi::nt::NetworkTableInstance::GetDefault()
                                .GetStructArrayTopic<wpi::math::SwerveModuleVelocity>(fullKeyName)
                                .Publish());
  it->second.Set(value);
}

void Log(const std::string& keyName, wpi::units::turn_t value) {
  Log(keyName + " (tr)", value.value());
}

void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::turn_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::degree_t value) {
  Log(keyName + " (deg)", value.value());
}

void Log(const std::string& keyName, wpi::units::turns_per_second_t value) {
  Log(keyName + " (tps)", value.value());
}

void Log(const std::string& keyName,
  ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::turns_per_second_squared_t value) {
  Log(keyName + " (tps_sq)", value.value());
}

void Log(const std::string& keyName,
  ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_squared_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::meter_t value) {
  Log(keyName + " (m)", value.value());
}

void Log(const std::string& keyName, wpi::units::meters_per_second_t value) {
  Log(keyName + " (mps)", value.value());
}

void Log(const std::string& keyName, wpi::units::meters_per_second_squared_t value) {
  Log(keyName + " (mps_sq)", value.value());
}

void Log(const std::string& keyName, wpi::units::volt_t value) {
  Log(keyName + " (V)", value.value());
}

void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::volt_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::ampere_t value) {
  Log(keyName + " (A)", value.value());
}

void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::ampere_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::second_t value) {
  Log(keyName + " (s)", value.value());
}

void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::second_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::units::kilogram_t value) {
  Log(keyName + " (kg)", value.value());
}

void Log(const std::string& keyName, wpi::units::celsius_t value) {
  Log(keyName + " (C)", value.value());
}

void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::celsius_t>& signal) {
  Log(keyName, signal.GetValue());
}

void Log(const std::string& keyName, wpi::math::Rotation2d value) {
  Log(keyName, value.Degrees());
}

void Log(const std::string& keyName, wpi::units::radian_t value) {
  Log(keyName + " (rad)", value.value());
}

double Tune(const std::string& keyName, double defaultValue) {
  double value = defaultValue;

  if (dashboard::ContainsKey(keyName)) {
    value = dashboard::GetNumber(keyName, defaultValue);
  } else {
    dashboard::PutNumber(keyName, defaultValue);
  }

  return value;
}

bool Tune(const std::string& keyName, bool defaultValue) {
  bool value = defaultValue;

  if (dashboard::ContainsKey(keyName)) {
    value = dashboard::GetBoolean(keyName, defaultValue);
  } else {
    dashboard::PutBoolean(keyName, defaultValue);
  }

  return value;
}

std::string Tune(const std::string& keyName, const std::string& defaultValue) {
  std::string value = defaultValue;

  if (dashboard::ContainsKey(keyName)) {
    value = dashboard::GetString(keyName, defaultValue);
  } else {
    dashboard::PutString(keyName, defaultValue);
  }

  return value;
}

wpi::units::turn_t Tune(const std::string& keyName, wpi::units::turn_t defaultValue) {
  return wpi::units::turn_t(Tune(keyName + " (deg)", defaultValue.value()));
}

wpi::units::degree_t Tune(const std::string& keyName, wpi::units::degree_t defaultValue) {
  return wpi::units::degree_t(Tune(keyName + " (deg)", defaultValue.value()));
}

wpi::units::turns_per_second_t Tune(
  const std::string& keyName, wpi::units::turns_per_second_t defaultValue) {
  return wpi::units::turns_per_second_t(Tune(keyName + " (tps)", defaultValue.value()));
}

wpi::units::turns_per_second_squared_t Tune(
  const std::string& keyName, wpi::units::turns_per_second_squared_t defaultValue) {
  return wpi::units::turns_per_second_squared_t(Tune(keyName + " (tps_sq)", defaultValue.value()));
}

wpi::units::meter_t Tune(const std::string& keyName, wpi::units::meter_t defaultValue) {
  return wpi::units::meter_t(Tune(keyName + " (m)", defaultValue.value()));
}

wpi::units::meters_per_second_t Tune(
  const std::string& keyName, wpi::units::meters_per_second_t defaultValue) {
  return wpi::units::meters_per_second_t(Tune(keyName + " (mps)", defaultValue.value()));
}

wpi::units::meters_per_second_squared_t Tune(
  const std::string& keyName, wpi::units::meters_per_second_squared_t defaultValue) {
  return wpi::units::meters_per_second_squared_t(Tune(keyName + " (mps_sq)", defaultValue.value()));
}

wpi::units::volt_t Tune(const std::string& keyName, wpi::units::volt_t defaultValue) {
  return wpi::units::volt_t(Tune(keyName + " (V)", defaultValue.value()));
}

wpi::units::ampere_t Tune(const std::string& keyName, wpi::units::ampere_t defaultValue) {
  return wpi::units::ampere_t(Tune(keyName + " (A)", defaultValue.value()));
}

wpi::units::second_t Tune(const std::string& keyName, wpi::units::second_t defaultValue) {
  return wpi::units::second_t(Tune(keyName + " (s)", defaultValue.value()));
}

wpi::units::kilogram_t Tune(const std::string& keyName, wpi::units::kilogram_t defaultValue) {
  return wpi::units::kilogram_t(Tune(keyName + " (kg)", defaultValue.value()));
}

wpi::units::celsius_t Tune(const std::string& keyName, wpi::units::celsius_t defaultValue) {
  return wpi::units::celsius_t(Tune(keyName + " (C)", defaultValue.value()));
}

wpi::math::Rotation2d Tune(const std::string& keyName, wpi::math::Rotation2d defaultValue) {
  return wpi::math::Rotation2d(Tune(keyName, defaultValue.Degrees()));
}

FieldDisplay::FieldDisplay() {
  dashboard::PutData("field", &_fieldDisplay);
}

void FieldDisplay::SetRobotPose(wpi::math::Pose2d pose) {
  _fieldDisplay.SetRobotPose(pose);
  dashboard::PutData("field", &_fieldDisplay);
}

void FieldDisplay::DisplayPose(const std::string& label, wpi::math::Pose2d pose) {
  _fieldDisplay.GetObject(label)->SetPose(pose);
  dashboard::PutData("field", &_fieldDisplay);
}

}  // namespace logger
