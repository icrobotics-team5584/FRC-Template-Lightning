#include <wpi/hardware/bus/CANPort.hpp>

#include <ctre/phoenix6/CANcoder.hpp>

#include "Constants.h"
#include "IOSwerve.h"
#include "devices/ICSpark.h"

class NeoIO : public SwerveIO {
 public:
  NeoIO(wpi::CANPort canPort, int turnCanID, int driveCanID, int encoderCanID,
    wpi::units::turn_t cancoderMagOffset);
  void ConfigTurnMotor() override;
  void SetDesiredAngle(wpi::units::degree_t angle) override;
  void SetAngle(wpi::units::turn_t angle) override;
  void SendSensorsToDash() override;
  void SetDesiredSpeed(
    wpi::units::meters_per_second_t speed, wpi::units::newton_t forceFF) override;
  void DriveStraightVolts(wpi::units::volt_t volts) override;
  void StopMotors() override;
  void UpdateSim(wpi::units::second_t deltaTime) override;
  void SetNeutralMode(bool brakeModeToggle) override;
  void ConfigDriveMotor() override;
  wpi::math::SwerveModulePosition GetPosition() override;
  wpi::math::Rotation2d GetAngle() override;
  wpi::math::Rotation2d GetDesiredAngle() override;
  wpi::units::meters_per_second_t GetSpeed() override;
  wpi::units::meters_per_second_t GetDesiredSpeed() override;
  wpi::units::volt_t GetDriveVoltage() override;
  wpi::math::SwerveModuleVelocity GetVelocity() override;
  wpi::math::SwerveModuleVelocity GetDesiredVelocity() override;
  wpi::units::radian_t GetDrivenRotations() override;

  static constexpr double TURNING_GEAR_RATIO = 150.0 / 7.0;
  static constexpr double DRIVE_GEAR_RATIO = 6.75;  // L2 - Fast kit
  static constexpr wpi::units::meter_t WHEEL_RADIUS = 49.5_mm;
  static constexpr wpi::units::meter_t WHEEL_CIRCUMFERENCE = 2 * std::numbers::pi * WHEEL_RADIUS;

  // Volts per module turn of error.
  static constexpr double TURN_P = 60.0;
  static constexpr double TURN_I = 0.0;
  static constexpr double TURN_D = 0;
  // Volts per wheel turn per second.
  static constexpr double DRIVE_P = 0.072;
  static constexpr double DRIVE_I = 0.0;
  static constexpr double DRIVE_D = 0.0;
  static constexpr double DRIVE_FF = 10.152;

 private:
  wpi::units::degree_t _desiredAngle;
  wpi::units::meters_per_second_t _desiredSpeed;

  devices::ICSparkMax _canTurnMotor;
  devices::ICSparkMax _canDriveMotor;
  ctre::phoenix6::hardware::CANcoder _canEncoder;
};
