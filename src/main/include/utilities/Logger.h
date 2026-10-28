#pragma once

#include "utilities/Dashboard.h"

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/driverstation/Alliance.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/MatchType.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/math/trajectory/Trajectory.hpp>
#include <wpi/smartdashboard/Field2d.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/torque.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <array>
#include <ctre/phoenix6/TalonFX.hpp>

namespace logger {
void LogFalcon(const std::string& name, ctre::phoenix6::hardware::TalonFX& talonFX);

void Log(std::string_view keyName, const wpi::telemetry::TelemetryLoggable* data);
void Log(std::string_view keyName, double value);
void Log(std::string_view keyName, int value);
void Log(std::string_view keyName, ctre::phoenix6::StatusSignal<double>& signal);
void Log(std::string_view keyName, bool value);
void Log(std::string_view keyName, std::string_view value);
void Log(std::string_view keyName, wpi::Alliance value);
void Log(std::string_view keyName, wpi::util::array<wpi::math::SwerveModuleVelocity, 4> velocities);
void Log(const std::string& keyName, wpi::units::turn_t value);
void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::turn_t>& signal);
void Log(const std::string& keyName, wpi::units::degree_t value);
void Log(const std::string& keyName, wpi::units::turns_per_second_t value);
void Log(
  const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_t>& signal);
void Log(const std::string& keyName, wpi::units::turns_per_second_squared_t value);
void Log(const std::string& keyName,
  ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_squared_t>& signal);
void Log(const std::string& keyName, wpi::units::meter_t value);
void Log(const std::string& keyName, wpi::units::meters_per_second_t value);
void Log(const std::string& keyName, wpi::units::meters_per_second_squared_t value);
void Log(const std::string& keyName, wpi::units::volt_t value);
void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::volt_t>& signal);
void Log(const std::string& keyName, wpi::units::ampere_t value);
void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::ampere_t>& signal);
void Log(const std::string& keyName, wpi::units::second_t value);
void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::second_t>& signal);
void Log(const std::string& keyName, wpi::units::kilogram_t value);
void Log(const std::string& keyName, wpi::units::celsius_t value);
void Log(const std::string& keyName, ctre::phoenix6::StatusSignal<wpi::units::celsius_t>& signal);
void Log(const std::string& keyName, wpi::math::Rotation2d value);
void Log(const std::string& keyName, wpi::units::radian_t value);

double Tune(const std::string& keyName, double defaultValue);
bool Tune(const std::string& keyName, bool defaultValue);
std::string Tune(const std::string& keyName, const std::string& defaultValue);
wpi::units::turn_t Tune(const std::string& keyName, wpi::units::turn_t defaultValue);
wpi::units::degree_t Tune(const std::string& keyName, wpi::units::degree_t defaultValue);
wpi::units::turns_per_second_t Tune(
  const std::string& keyName, wpi::units::turns_per_second_t defaultValue);
wpi::units::turns_per_second_squared_t Tune(
  const std::string& keyName, wpi::units::turns_per_second_squared_t defaultValue);
wpi::units::meter_t Tune(const std::string& keyName, wpi::units::meter_t defaultValue);
wpi::units::meters_per_second_t Tune(
  const std::string& keyName, wpi::units::meters_per_second_t defaultValue);
wpi::units::meters_per_second_squared_t Tune(
  const std::string& keyName, wpi::units::meters_per_second_squared_t defaultValue);
wpi::units::volt_t Tune(const std::string& keyName, wpi::units::volt_t defaultValue);
wpi::units::ampere_t Tune(const std::string& keyName, wpi::units::ampere_t defaultValue);
wpi::units::second_t Tune(const std::string& keyName, wpi::units::second_t defaultValue);
wpi::units::kilogram_t Tune(const std::string& keyName, wpi::units::kilogram_t defaultValue);
wpi::units::celsius_t Tune(const std::string& keyName, wpi::units::celsius_t defaultValue);
wpi::math::Rotation2d Tune(const std::string& keyName, wpi::math::Rotation2d defaultValue);

class FieldDisplay {
 public:
  FieldDisplay();

  static FieldDisplay& GetInstance() {
    static FieldDisplay inst;
    return inst;
  }

  void SetRobotPose(wpi::math::Pose2d pose);
  void DisplayPose(const std::string& label, wpi::math::Pose2d pose);
  template <typename Sample>
  void DisplayTrajectory(const std::string& name, const wpi::math::Trajectory<Sample>& trajectory) {
    _fieldDisplay.GetObject(name)->SetTrajectory(trajectory);
    dashboard::PutData("field", &_fieldDisplay);
  }

 private:
  wpi::Field2d _fieldDisplay;
};

};  // namespace logger