#pragma once

#include "utilities/ICTunableTable.h"
#include "utilities/SwerveModule.h"

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/commands2/button/CommandXboxController.hpp>
#include <wpi/commands2/sysid/SysIdRoutine.hpp>
#include <wpi/math/filter/SlewRateLimiter.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/SwerveDriveKinematics.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/tunables/Tunables.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/tunable.hpp>

#include <numbers>

#include "Constants.h"
#include "DrivebaseConfig.h"
#include "devices/ICPigeon2.h"
#include "simulation/PlanarBody.h"

class SubDrivebase : public wpi::cmd::SubsystemBase {
 public:
  enum class PoseSource { SENSOR_ESTIMATE, SIM_WORLD };

  // Selects the pose used by drive-to-pose commands. SIM_WORLD requires live simulation.
  explicit SubDrivebase(PoseSource poseSource = PoseSource::SENSOR_ESTIMATE);
  ~SubDrivebase() override;

  static SubDrivebase& GetInstance() {
    static SubDrivebase instance;
    return instance;
  }

  // Periodics
  void Periodic() override;
  void SimulationPeriodic() override;

  void Log();
  void UpdateOdometry();

  void SyncSensors();
  void ResetGyroHeading(wpi::units::degree_t startingAngle = 0_deg);

  void SetBrakeMode(bool mode);

  /* Getters & calculations*/

  wpi::math::Rotation2d GetGyroAngle(bool allianceRelative = false);
  wpi::units::degree_t GetPitch();
  wpi::units::degree_t GetRoll();
  wpi::units::degree_t GetApproxTiltMagnitude();

  wpi::units::degrees_per_second_t GetDesiredAngularVelocity();
  wpi::units::meters_per_second_t GetVelocity();
  wpi::math::ChassisVelocities GetChassisVelocities(bool fieldRelative = true);
  wpi::math::ChassisVelocities GetDesiredChassisVelocities(bool fieldRelative = true);
  // Returns the arena pose and field-relative velocity after stepping or resetting the body.
  // Requires an active simulated drivebase body.
  simulation::PlanarBodyState GetSimState() const;

  wpi::units::turns_per_second_t CalcRotateSpeed(
    wpi::units::turn_t currentAngle, wpi::units::turn_t targetAngle);
  wpi::units::degree_t GetRotationError();

  wpi::math::ChassisVelocities CalcDriveToPoseVelocities(wpi::math::Pose2d targetPose);
  wpi::math::ChassisVelocities CalcJoystickVelocities(wpi::cmd::CommandXboxController& controller);

  void SetPose(wpi::math::Pose2d pose);
  bool IsAtPose(wpi::math::Pose2d pose, wpi::units::meter_t posErrorTolerance = 2_cm,
    wpi::units::degree_t rotErrorTolerance = 2_deg);
  wpi::util::array<wpi::math::SwerveModulePosition, 4U> GetSwervePositions();

  /* Commands */

  // Drive
  wpi::cmd::CommandPtr Drive(
    const std::function<wpi::math::ChassisVelocities()>& velocities, bool fieldOriented);
  wpi::cmd::CommandPtr JoystickDrive(wpi::cmd::CommandXboxController& controller,
    bool fieldOriented = true, double speedScaling = 1.0, double rotationScaling = 1.0);
  wpi::cmd::CommandPtr JoystickDriveWithAngle(wpi::cmd::CommandXboxController& controller,
    const std::function<wpi::units::degree_t()>& target, double speedScaling = 1.0);
  wpi::cmd::CommandPtr LockWheelsInXShape();
  wpi::cmd::CommandPtr DriveToPose(const std::function<wpi::math::Pose2d()>& pose,
    double speedScaling = 1, wpi::units::meter_t posErrorTolerance = 2_cm,
    wpi::units::degree_t rotErrorTolerance = 2_deg, bool flipForRedAlliance = true);
  wpi::cmd::CommandPtr RotateTo(const std::function<wpi::units::turn_t()>& targetAngle);

  // Localise sensors
  wpi::cmd::CommandPtr SyncSensor();
  wpi::cmd::CommandPtr ZeroRotation(const std::function<wpi::units::degree_t()>& startingAngle);

  // Characterisation
  wpi::cmd::CommandPtr CharacteriseWheels();

  wpi::cmd::CommandPtr SysIdQuasistatic(wpi::cmd::sysid::Direction direction) {
    return _sysIdRoutine.Quasistatic(direction);
  }
  wpi::cmd::CommandPtr SysIdDynamic(wpi::cmd::sysid::Direction direction) {
    return _sysIdRoutine.Dynamic(direction);
  }

 private:
  static ctre::phoenix6::configs::Pigeon2Configuration MakeGyroConfig();
  wpi::math::Pose2d GetCommandPose();

  void Drive(wpi::math::ChassisVelocities velocities, bool fieldRelative,
    std::optional<std::array<wpi::units::newton_t, 4>> xForceFeedforwards = std::nullopt,
    std::optional<std::array<wpi::units::newton_t, 4>> yForceFeedforwards = std::nullopt);

  // Telemetry
  wpi::telemetry::TelemetryTable& _telemetry = wpi::telemetry::GetTable("Drivebase");

  // Tunables
  ICTunableTable _tunables{"Drivebase/tunable"};
  wpi::tunables::TunableDouble _joystickDeadband =
    _tunables.Add("joystickDeadband", drivebaseConfig::JOYSTICK_DEADBAND);
  wpi::tunables::Tunable<wpi::units::meters_per_second_t> _maxVelocity =
    _tunables.Add("maxVelocity", drivebaseConfig::MAX_VELOCITY);
  wpi::tunables::Tunable<wpi::units::turns_per_second_t> _maxAngularVelocity =
    _tunables.Add("maxAngularVelocity", drivebaseConfig::MAX_TELEOP_ANGULAR_VELOCITY);
  wpi::tunables::TunableDouble _maxJoystickAccel =
    _tunables.Add("maxJoystickAccel", drivebaseConfig::MAX_JOYSTICK_ACCEL);
  wpi::tunables::TunableDouble _maxAngularJoystickAccel =
    _tunables.Add("maxAngularJoystickAccel", drivebaseConfig::MAX_ANGULAR_JOYSTICK_ACCEL);
  wpi::tunables::TunableDouble _translationExponent =
    _tunables.Add("translationExponent", drivebaseConfig::TRANSLATION_EXPONENT);
  wpi::tunables::TunableDouble _rotationExponent =
    _tunables.Add("rotationExponent", drivebaseConfig::ROTATION_EXPONENT);
  wpi::tunables::TunableBool _voltageFFEnabled = _tunables.Add("voltageFFEnabled", true);

  const PoseSource _poseSource;
  simulation::BodyHandle _simBody;
  wpi::math::ChassisVelocities _simDriveVelocity;

  // Gyro
  devices::ICPigeon2 _gyro{"Drivebase/Gyro", can0::PORT, can0::GYRO, MakeGyroConfig()};

  // Swerve
  SwerveModule _frontLeft{"FrontLeft", can0::PORT, can0::DRIVEBASE_FRONT_LEFT_DRIVE,
    can0::DRIVEBASE_FRONT_LEFT_TURN, can0::DRIVEBASE_FRONT_LEFT_ENCODER,
    drivebaseConfig::FRONT_LEFT_MAG_OFFSET};
  SwerveModule _frontRight{"FrontRight", can0::PORT, can0::DRIVEBASE_FRONT_RIGHT_DRIVE,
    can0::DRIVEBASE_FRONT_RIGHT_TURN, can0::DRIVEBASE_FRONT_RIGHT_ENCODER,
    drivebaseConfig::FRONT_RIGHT_MAG_OFFSET};
  SwerveModule _backLeft{"BackLeft", can0::PORT, can0::DRIVEBASE_BACK_LEFT_DRIVE,
    can0::DRIVEBASE_BACK_LEFT_TURN, can0::DRIVEBASE_BACK_LEFT_ENCODER,
    drivebaseConfig::BACK_LEFT_MAG_OFFSET};
  SwerveModule _backRight{"BackRight", can0::PORT, can0::DRIVEBASE_BACK_RIGHT_DRIVE,
    can0::DRIVEBASE_BACK_RIGHT_TURN, can0::DRIVEBASE_BACK_RIGHT_ENCODER,
    drivebaseConfig::BACK_RIGHT_MAG_OFFSET};

  wpi::math::SwerveDriveKinematics<4> _kinematics{drivebaseConfig::FL_POSITION,
    drivebaseConfig::FR_POSITION, drivebaseConfig::BL_POSITION, drivebaseConfig::BR_POSITION};

  // P2P
  wpi::math::PIDController _translationP2pController =
    wpi::math::PIDController(drivebaseConfig::P2P_TRANSLATION_PID[0],
      drivebaseConfig::P2P_TRANSLATION_PID[1], drivebaseConfig::P2P_TRANSLATION_PID[2]);
  wpi::math::PIDController _rotationP2pController =
    wpi::math::PIDController(drivebaseConfig::P2P_ROTATION_PID[0],
      drivebaseConfig::P2P_ROTATION_PID[1], drivebaseConfig::P2P_ROTATION_PID[2]);

  wpi::math::SlewRateLimiter<wpi::units::meters_per_second> _xP2pLimiter{
    drivebaseConfig::MAX_P2P_ACCEL};
  wpi::math::SlewRateLimiter<wpi::units::meters_per_second> _yP2pLimiter{
    drivebaseConfig::MAX_P2P_ACCEL};
  wpi::math::SlewRateLimiter<wpi::units::turns_per_second> _rotP2pLimiter{
    drivebaseConfig::MAX_P2P_ANGULAR_ACCEL};

  wpi::units::meters_per_second_squared_t _tunedMaxP2pAccel = drivebaseConfig::MAX_P2P_ACCEL;
  wpi::units::turns_per_second_squared_t _tunedMaxP2pAngAccel =
    drivebaseConfig::MAX_P2P_ANGULAR_ACCEL;
  wpi::math::SlewRateLimiter<wpi::units::meters_per_second> _p2pTranslationLimiter{
    _tunedMaxP2pAccel};
  wpi::math::SlewRateLimiter<wpi::units::turns_per_second> _p2pRotationLimiter{
    _tunedMaxP2pAngAccel};

  // Joystick controller rate limiters
  double _tunedMaxJoystickAccel = drivebaseConfig::MAX_JOYSTICK_ACCEL;
  double _tunedMaxAngularJoystickAccel = drivebaseConfig::MAX_ANGULAR_JOYSTICK_ACCEL;
  wpi::math::SlewRateLimiter<wpi::units::scalar> _xStickLimiter{_tunedMaxJoystickAccel / 1_s};
  wpi::math::SlewRateLimiter<wpi::units::scalar> _yStickLimiter{_tunedMaxJoystickAccel / 1_s};
  wpi::math::SlewRateLimiter<wpi::units::scalar> _rotStickLimiter{
    _tunedMaxAngularJoystickAccel / 1_s};

  // Sysid
  wpi::cmd::sysid::SysIdRoutine _sysIdRoutine{
    wpi::cmd::sysid::Config{std::nullopt, std::nullopt, std::nullopt, nullptr},
    wpi::cmd::sysid::Mechanism{[this](wpi::units::volt_t driveVoltage) {
                                 _simDriveVelocity = {};
                                 _frontLeft.DriveStraightVolts(driveVoltage);
                                 _backLeft.DriveStraightVolts(driveVoltage);
                                 _frontRight.DriveStraightVolts(driveVoltage);
                                 _backRight.DriveStraightVolts(driveVoltage);
                               },
      [this](wpi::sysid::SysIdRoutineLog* log) {
        log->Motor("drive-left")
          .voltage(_frontLeft.GetDriveVoltage())
          .position(_frontLeft.GetDrivenRotations().convert<wpi::units::turns>())
          .velocity(_frontLeft.GetSpeed());
        log->Motor("drive-right")
          .voltage(_frontRight.GetDriveVoltage())
          .position(_frontRight.GetDrivenRotations().convert<wpi::units::turns>())
          .velocity(_frontRight.GetSpeed());
      },
      this}};
};
