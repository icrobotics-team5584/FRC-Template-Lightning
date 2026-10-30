#include "subsystems/SubDrivebase.h"

#include "utilities/ICGeometry.h"
#include "utilities/Logger.h"
#include "utilities/PoseHandler.h"

#include <wpi/framework/RobotBase.hpp>
#include <wpi/system/Timer.hpp>

SubDrivebase::SubDrivebase() {
  logger::Log("Drivebase/P2P/Rotation Controller", &_rotationP2pController);
  logger::Log("Drivebase/P2P/Translation Controller", &_translationP2pController);

  _rotationP2pController.EnableContinuousInput(-0.5, 0.5);

  ctre::phoenix6::configs::Pigeon2Configuration gyroConfig;
  gyroConfig.MountPose.MountPosePitch = 0_deg;
  gyroConfig.MountPose.MountPoseRoll = 0_deg;
  gyroConfig.MountPose.MountPoseYaw = 0_deg;
  _gyro.GetConfigurator().Apply(gyroConfig);
}

void SubDrivebase::Periodic() {
  auto loopStart = wpi::Timer::GetMonotonicTimestamp();

  Log();
  UpdateOdometry();

  logger::Log("Drivebase/Loop Time", (wpi::Timer::GetMonotonicTimestamp() - loopStart));
}

void SubDrivebase::SimulationPeriodic() {
  _frontLeft.UpdateSim(20_ms);
  _frontRight.UpdateSim(20_ms);
  _backLeft.UpdateSim(20_ms);
  _backRight.UpdateSim(20_ms);

  auto rotSpeed = _kinematics
                    .ToChassisVelocities(_frontLeft.GetVelocity(), _frontRight.GetVelocity(),
                      _backLeft.GetVelocity(), _backRight.GetVelocity())
                    .omega;
  wpi::units::radian_t changeInRot = rotSpeed * 20_ms;
  wpi::units::degree_t newHeading = GetGyroAngle().RotateBy(changeInRot).Degrees();
  _gyro.SetYaw(newHeading);

  wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions = {_frontLeft.GetPosition(),
    _frontRight.GetPosition(), _backLeft.GetPosition(), _backRight.GetPosition()};

  PoseHandler::GetInstance().AddSimOdometryMeasurement(
    GetGyroAngle(), positions, true, PoseHandler::GetInstance().GetPose().Rotation());
}

// Commands

void SubDrivebase::Log() {
  logger::Log("Drivebase/Coast Button", CheckCoastButton().Get());

  // Gyro
  logger::Log("Drivebase/GyroAngle/Roll", SubDrivebase::GetInstance().GetRoll());
  logger::Log("Drivebase/GyroAngle/Pitch", SubDrivebase::GetInstance().GetPitch());
  logger::Log("Drivebase/GyroAngle/ApproxTiltMagnitude", GetApproxTiltMagnitude());

  // Velocities
  logger::Log("Drivebase/velocity", GetVelocity());
  logger::Log("Drivebase/velocity/desired field relative vx", GetDesiredChassisVelocities().vx);
  logger::Log("Drivebase/velocity/desired field relative vy", GetDesiredChassisVelocities().vy);
  logger::Log("Drivebase/velocity/desired angular velocity", GetDesiredAngularVelocity());
  logger::Log("Drivebase/velocity/field relative vx", GetChassisVelocities().vx);
  logger::Log("Drivebase/velocity/field relative vy", GetChassisVelocities().vy);

  // Swerve module velocities
  logger::Log("Drivebase/Internal Encoder Swerve Velocities",
    wpi::util::array{_frontLeft.GetVelocity(), _frontRight.GetVelocity(), _backLeft.GetVelocity(),
      _backRight.GetVelocity()});
  logger::Log("Drivebase/CANCoder Swerve Velocities",
    wpi::util::array{_frontLeft.GetVelocityWithCanCoderAngle(),
      _frontRight.GetVelocityWithCanCoderAngle(), _backLeft.GetVelocityWithCanCoderAngle(),
      _backRight.GetVelocityWithCanCoderAngle()});
  logger::Log("Drivebase/Pigeon raw angle", _gyro.GetYaw().GetValue().value());
  logger::Log("Drivebase/Pigeon raw Rotation2d", _gyro.GetRotation2d().Degrees());

  // Distance driven
  logger::Log("Drivebase/DistanceDrivenRotations/fl", _frontLeft.GetDrivenRotations());
  logger::Log("Drivebase/DistanceDrivenRotations/fr", _frontRight.GetDrivenRotations());
  logger::Log("Drivebase/DistanceDrivenRotations/bl", _backLeft.GetDrivenRotations());
  logger::Log("Drivebase/DistanceDrivenRotations/br", _backRight.GetDrivenRotations());

  // Log modules
  _frontLeft.SendSensorsToDash();
  _frontRight.SendSensorsToDash();
  _backLeft.SendSensorsToDash();
  _backRight.SendSensorsToDash();
}

wpi::util::array<wpi::math::SwerveModulePosition, 4U> SubDrivebase::GetSwervePositions() {
  return {_frontLeft.GetPosition(), _frontRight.GetPosition(), _backLeft.GetPosition(),
    _backRight.GetPosition()};
}

void SubDrivebase::UpdateOdometry() {
  wpi::util::array<wpi::math::SwerveModulePosition, 4U> positions = GetSwervePositions();

  if (wpi::MatchState::GetAlliance().value_or(wpi::Alliance::BLUE) == wpi::Alliance::BLUE) {
    PoseHandler::GetInstance().AddOdometryMeasurement(GetGyroAngle(), positions);
  } else {
    PoseHandler::GetInstance().AddOdometryMeasurement(GetGyroAngle() - 180_deg, positions);
  }
}

void SubDrivebase::SyncSensors() {
  _frontLeft.SyncSensors();
  _frontRight.SyncSensors();
  _backLeft.SyncSensors();
  _backRight.SyncSensors();

  _frontLeft.ConfigTurnMotor();
  _frontRight.ConfigTurnMotor();
  _backLeft.ConfigTurnMotor();
  _backRight.ConfigTurnMotor();
}

wpi::cmd::CommandPtr SubDrivebase::SyncSensor() {
  return RunOnce([this] { SyncSensors(); });
}

void SubDrivebase::ResetGyroHeading(wpi::units::degree_t startingAngle) {
  _gyro.SetYaw(startingAngle);
}

wpi::cmd::CommandPtr SubDrivebase::ZeroRotation(
  const std::function<wpi::units::degree_t()>& startingAngle) {
  return RunOnce([this, startingAngle] {
    auto startingAngleVal = startingAngle();
    logger::Log("Drivebase/ZeroRotation/startingAngle", startingAngleVal);

    ResetGyroHeading(startingAngleVal);
    wpi::math::Pose2d oldPose = PoseHandler::GetInstance().GetPose();

    wpi::math::Pose2d newPose{oldPose.X(), oldPose.Y(), startingAngleVal};

    PoseHandler::GetInstance().SetPose(newPose, GetSwervePositions());
  });
}

void SubDrivebase::SetBrakeMode(bool mode) {
  _frontLeft.SetBreakMode(mode);
  _frontRight.SetBreakMode(mode);
  _backLeft.SetBreakMode(mode);
  _backRight.SetBreakMode(mode);
}

void SubDrivebase::Drive(wpi::math::ChassisVelocities velocities, bool fieldRelative,
  std::optional<std::array<wpi::units::newton_t, 4>> xForceFeedforwards,
  std::optional<std::array<wpi::units::newton_t, 4>> yForceFeedforwards) {
  if (fieldRelative) {
    // velocities provided as field relative, convert to robot relative
    velocities = velocities.ToRobotRelative(GetGyroAngle());
  }

  // Discretize to get rid of translational drift while rotating
  velocities = velocities.Discretize(60_ms);

  // Apply speed limit to all modules
  auto moduleVelocities = _kinematics.ToSwerveModuleVelocities(velocities);
  moduleVelocities =
    wpi::math::SwerveDriveKinematics<4>::DesaturateWheelVelocities(moduleVelocities,
      dashboard::GetNumber("Drivebase/Config/Max Velocity", drivebaseConfig::MAX_VELOCITY.value()) *
        1_mps);

  // Extract force feedforwards
  std::array<wpi::units::newton_t, 4> defaults{0_N, 0_N, 0_N, 0_N};
  auto [flXForce, frXForce, blXForce, brXForce] = xForceFeedforwards.value_or(defaults);
  auto [flYForce, frYForce, blYForce, brYForce] = yForceFeedforwards.value_or(defaults);

  // Sending targets to modules
  logger::Log("Drivebase/Desired Swerve Velocities", moduleVelocities);
  auto [fl, fr, bl, br] = moduleVelocities;
  _frontLeft.SetDesiredVelocity(fl, flXForce, flYForce);
  _frontRight.SetDesiredVelocity(fr, frXForce, frYForce);
  _backLeft.SetDesiredVelocity(bl, blXForce, blYForce);
  _backRight.SetDesiredVelocity(br, brXForce, brYForce);
}

wpi::cmd::CommandPtr SubDrivebase::Drive(
  const std::function<wpi::math::ChassisVelocities()>& velocities, bool fieldOriented) {
  return Run([this, velocities, fieldOriented] {
    Drive(velocities(), fieldOriented);
  }).FinallyDo([this] {
    Drive({0_mps, 0_mps, 0_deg_per_s}, false);
  });
}

wpi::cmd::CommandPtr SubDrivebase::LockWheelsInXShape() {
  return Run([this] {
    auto fl = wpi::math::SwerveModuleVelocity{0_mps, wpi::math::Rotation2d{45_deg}};
    auto fr = wpi::math::SwerveModuleVelocity{0_mps, wpi::math::Rotation2d{135_deg}};
    auto bl = wpi::math::SwerveModuleVelocity{0_mps, wpi::math::Rotation2d{135_deg}};
    auto br = wpi::math::SwerveModuleVelocity{0_mps, wpi::math::Rotation2d{45_deg}};

    _frontLeft.SetDesiredVelocity(fl);
    _frontRight.SetDesiredVelocity(fr);
    _backLeft.SetDesiredVelocity(bl);
    _backRight.SetDesiredVelocity(br);
  });
}

// Getters & calculations
wpi::math::Rotation2d SubDrivebase::GetGyroAngle(bool allianceRelative) {
  auto alliance = wpi::MatchState::GetAlliance();
  if (!allianceRelative || alliance.value_or(wpi::Alliance::BLUE) == wpi::Alliance::BLUE) {
    return _gyro.GetRotation2d();
  }
  return _gyro.GetRotation2d() - 180_deg;
}

wpi::units::degree_t SubDrivebase::GetPitch() {
  return (_gyro.GetPitch().GetValue());
}

wpi::units::degree_t SubDrivebase::GetRoll() {
  return (_gyro.GetRoll().GetValue());
}

wpi::units::degree_t SubDrivebase::GetApproxTiltMagnitude() {
  // This is only accurate for small pitch and roll angles
  return wpi::units::math::hypot(GetPitch(), GetRoll());
}

wpi::units::meters_per_second_t SubDrivebase::GetVelocity() {
  auto velocities = _kinematics.ToChassisVelocities(_frontLeft.GetVelocity(),
    _frontRight.GetVelocity(), _backLeft.GetVelocity(), _backRight.GetVelocity());
  return wpi::units::math::hypot(velocities.vx, velocities.vy);
}

wpi::math::ChassisVelocities SubDrivebase::GetChassisVelocities(bool fieldRelative) {
  auto velocities = _kinematics.ToChassisVelocities(_frontLeft.GetVelocity(),
    _frontRight.GetVelocity(), _backLeft.GetVelocity(), _backRight.GetVelocity());
  if (fieldRelative) {
    velocities = velocities.ToFieldRelative(GetGyroAngle(true).Degrees());
  }

  return velocities;
}

wpi::math::ChassisVelocities SubDrivebase::GetDesiredChassisVelocities(bool fieldRelative) {
  auto velocities = _kinematics.ToChassisVelocities(_frontLeft.GetDesiredVelocity(),
    _frontRight.GetDesiredVelocity(), _backLeft.GetDesiredVelocity(),
    _backRight.GetDesiredVelocity());
  if (fieldRelative) {
    velocities = velocities.ToFieldRelative(GetGyroAngle(false).Degrees());
  }

  return velocities;
}

wpi::units::degrees_per_second_t SubDrivebase::GetDesiredAngularVelocity() {
  auto velocities = _kinematics.ToChassisVelocities(_frontLeft.GetDesiredVelocity(),
    _frontRight.GetDesiredVelocity(), _backLeft.GetDesiredVelocity(),
    _backRight.GetDesiredVelocity());
  return velocities.omega;
}

wpi::cmd::Trigger SubDrivebase::CheckCoastButton() {
  return wpi::cmd::Trigger{[this] { return !_toggleBrakeCoast.Get(); }};
}

wpi::units::turns_per_second_t SubDrivebase::CalcRotateSpeed(
  wpi::units::turn_t currentAngle, wpi::units::turn_t targetAngle) {
  auto omega =
    _rotationP2pController.Calculate(currentAngle.value(), targetAngle.value()) * 1_rad_per_s;
  return omega;
}

wpi::units::degree_t SubDrivebase::GetRotationError() {
  wpi::units::degree_t error = wpi::units::turn_t(_rotationP2pController.GetError());
  logger::Log("Rotation error", error);
  return error;
}

wpi::cmd::CommandPtr SubDrivebase::RotateTo(
  const std::function<wpi::units::turn_t()>& targetAngle) {
  return Drive(
    [this, targetAngle] {
      wpi::units::turn_t current = wpi::math::AngleModulus(GetGyroAngle(true).Radians());
      wpi::units::turn_t target = wpi::math::AngleModulus(targetAngle());
      wpi::units::turns_per_second_t rotationSpeed = CalcRotateSpeed(current, target);
      return wpi::math::ChassisVelocities{0_mps, 0_mps, rotationSpeed};
    },
    true);
}

wpi::math::ChassisVelocities SubDrivebase::CalcDriveToPoseVelocities(wpi::math::Pose2d targetPose) {
  // Find target and current values
  wpi::units::meter_t targetXMeters = targetPose.X();
  wpi::units::meter_t targetYMeters = targetPose.Y();
  wpi::units::turn_t targetRotation = targetPose.Rotation().Radians();

  wpi::math::Pose2d currentPose = PoseHandler::GetInstance().GetPose();
  wpi::units::meter_t currentXMeters = currentPose.X();
  wpi::units::meter_t currentYMeters = currentPose.Y();
  wpi::units::turn_t currentRotation =
    wpi::math::InputModulus(GetGyroAngle(true).Degrees(), -180_deg, 180_deg);

  // Create a vector between current position and target position
  wpi::math::Translation2d translationVector =
    wpi::math::Translation2d(targetXMeters - currentXMeters, targetYMeters - currentYMeters);

  // Use PID controllers to calculate speeds
  auto translationSpeed =
    _translationP2pController.Calculate(0, translationVector.Norm().value()) * 1_mps;
  auto rotationSpeed =
    _rotationP2pController.Calculate(currentRotation.value(), targetRotation.value()) * 1_rad_per_s;

  // Clamp translation speed to max velocity
  translationSpeed = std::clamp(
    translationSpeed, -drivebaseConfig::MAX_P2P_VELOCITY, drivebaseConfig::MAX_P2P_VELOCITY);

  // Convert Polar back into Cartesian X and Y
  wpi::math::Translation2d translationSpeedVector = wpi::math::Translation2d(
    (translationSpeed.value() * 1_m), translationVector.Angle().value_or(wpi::math::Rotation2d{}));
  wpi::units::meters_per_second_t xSpeed = translationSpeedVector.X().value() * 1_mps;
  wpi::units::meters_per_second_t ySpeed = translationSpeedVector.Y().value() * 1_mps;

  // Limit acceleration
  xSpeed = _xP2pLimiter.Calculate(xSpeed);
  ySpeed = _yP2pLimiter.Calculate(ySpeed);
  rotationSpeed = _rotP2pLimiter.Calculate(rotationSpeed);

  if (wpi::MatchState::GetAlliance() == wpi::Alliance::RED) {
    xSpeed *= -1;
    ySpeed *= -1;
  }

  // Logging
  std::string logPath = "Drivebase/DriveToPose/";
  logger::Log(logPath + "Calc x speed", xSpeed);
  logger::Log(logPath + "Calc y speed", ySpeed);
  logger::Log(logPath + "Calc rot speed", rotationSpeed);
  logger::Log(logPath + "Target pose Y", targetYMeters);
  logger::Log(logPath + "Target pose X", targetXMeters);
  logger::Log(logPath + "Target rotation", targetRotation);
  logger::Log(logPath + "Current pose X", currentXMeters);
  logger::Log(logPath + "Current pose Y", currentYMeters);
  logger::Log(logPath + "Current rotation", currentRotation);
  return wpi::math::ChassisVelocities{xSpeed, ySpeed, rotationSpeed};
}

bool SubDrivebase::IsAtPose(wpi::math::Pose2d pose, wpi::units::meter_t posErrorTolerance,
  wpi::units::degree_t rotErrorTolerance) {
  auto currentPose = PoseHandler::GetInstance().GetPose();
  auto rotError = GetGyroAngle(true) - pose.Rotation();
  auto posError = currentPose.Translation().Distance(pose.Translation());

  logger::FieldDisplay::GetInstance().DisplayPose("Drivebase/IsAtPose/Current pose", currentPose);
  logger::FieldDisplay::GetInstance().DisplayPose("Drivebase/IsAtPose/Target pose", pose);

  logger::Log("Drivebase/IsAtPose/rotError", rotError.Degrees());
  logger::Log("Drivebase/IsAtPose/posError", posError);

  bool atPose = (wpi::units::math::abs(rotError.Degrees()) < rotErrorTolerance) &&
                (posError < posErrorTolerance);
  logger::Log("Drivebase/IsAtPose/IsAtPose", atPose);
  return atPose;
}

wpi::cmd::CommandPtr SubDrivebase::DriveToPose(const std::function<wpi::math::Pose2d()>& pose,
  double speedScaling, wpi::units::meter_t posErrorTolerance,
  wpi::units::degree_t rotErrorTolerance, bool flipForRedAlliance) {
  auto fieldRelativePose = [pose, flipForRedAlliance] {
    return flipForRedAlliance ? icGeometry::GetFieldRelativePose(pose()) : pose();
  };

  return Drive(
    [this, fieldRelativePose, speedScaling] {
      auto pose = fieldRelativePose();
      return CalcDriveToPoseVelocities(pose) * speedScaling;
    },
    true)
    .Until([this, fieldRelativePose, posErrorTolerance, rotErrorTolerance] {
      return IsAtPose(fieldRelativePose(), posErrorTolerance, rotErrorTolerance);
    });
}

wpi::math::ChassisVelocities SubDrivebase::CalcJoystickVelocities(
  wpi::cmd::CommandXboxController& controller) {
  std::string configPath = "Drivebase/Config/";
  auto deadband =
    logger::Tune(configPath + "Joystick Deadband", drivebaseConfig::JOYSTICK_DEADBAND);
  auto maxVelocity = logger::Tune(configPath + "Max Velocity", drivebaseConfig::MAX_VELOCITY);
  auto maxAngularVelocity =
    logger::Tune(configPath + "Max Angular Velocity", drivebaseConfig::MAX_TELEOP_ANGULAR_VELOCITY);
  auto maxJoystickAccel =
    logger::Tune(configPath + "Max Joystick Accel", drivebaseConfig::MAX_JOYSTICK_ACCEL);
  auto maxAngularJoystickAccel = logger::Tune(
    configPath + "Max Joystick Angular Accel", drivebaseConfig::MAX_ANGULAR_JOYSTICK_ACCEL);
  auto translationExponent = logger::Tune(
    configPath + "Joystick Translation Exponent", drivebaseConfig::TRANSLATION_EXPONENT);
  auto rotationExponent =
    logger::Tune(configPath + "Joystick Rotation Exponent", drivebaseConfig::ROTATION_EXPONENT);

  // Recreate slew rate limiters if limits have changed
  if (maxJoystickAccel != _tunedMaxJoystickAccel) {
    _xStickLimiter = wpi::math::SlewRateLimiter<wpi::units::scalar>{maxJoystickAccel / 1_s};
    _yStickLimiter = wpi::math::SlewRateLimiter<wpi::units::scalar>{maxJoystickAccel / 1_s};
    _tunedMaxJoystickAccel = maxJoystickAccel;
  }
  if (maxAngularJoystickAccel != _tunedMaxAngularJoystickAccel) {
    _rotStickLimiter =
      wpi::math::SlewRateLimiter<wpi::units::scalar>{maxAngularJoystickAccel / 1_s};
    _tunedMaxAngularJoystickAccel = maxAngularJoystickAccel;
  }

  // Apply deadbands
  double rawTranslationY = wpi::math::ApplyDeadband(-controller.GetLeftY(), deadband);
  double rawTranslationX = wpi::math::ApplyDeadband(-controller.GetLeftX(), deadband);
  double rawRotation = wpi::math::ApplyDeadband(-controller.GetRightX(), deadband);

  // Convert cartesian (x, y) translation stick coordinates to polar (R, theta) and scale R-value
  double rawTranslationR = std::min(1.0, sqrt(pow(rawTranslationX, 2) + pow(rawTranslationY, 2)));
  double translationTheta = atan2(rawTranslationY, rawTranslationX);
  double scaledTranslationR = pow(rawTranslationR, translationExponent);

  // Convert polar coordinates (with scaled R-value) back to cartesian; scale rotation as well
  double scaledTranslationY = scaledTranslationR * sin(translationTheta);
  double scaledTranslationX = scaledTranslationR * cos(translationTheta);

  double scaledRotation = pow(rawRotation, rotationExponent);
  // Bring back any negatives that may have been lost by applying the exponent
  if (rawRotation < 0 && scaledRotation > 0) {
    scaledRotation *= 1;
  }

  // Apply joystick rate limits and calculate speed
  auto forwardSpeed = _yStickLimiter.Calculate(scaledTranslationY) * maxVelocity;
  auto sidewaysSpeed = _xStickLimiter.Calculate(scaledTranslationX) * maxVelocity;
  auto rotationSpeed = _rotStickLimiter.Calculate(scaledRotation) * maxAngularVelocity;

  // logger things
  std::string joystickScalingPath = "Drivebase/JoystickScaling/";
  logger::Log(joystickScalingPath + "rawTranslationY", rawTranslationY);
  logger::Log(joystickScalingPath + "rawTranslationX", rawTranslationX);
  logger::Log(joystickScalingPath + "rawTranslationR", rawTranslationR);
  logger::Log(joystickScalingPath + "translationTheta (degrees)",
    translationTheta *
      (180 / std::numbers::pi));  // Multiply by 180/pi to convert radians to degrees
  logger::Log(joystickScalingPath + "scaledTranslationR", scaledTranslationR);
  logger::Log(joystickScalingPath + "scaledTranslationY", scaledTranslationY);
  logger::Log(joystickScalingPath + "scaledTranslationX", scaledTranslationX);
  logger::Log(joystickScalingPath + "rawRotation", rawRotation);
  logger::Log(joystickScalingPath + "scaledRotation", scaledRotation);

  return wpi::math::ChassisVelocities{forwardSpeed, sidewaysSpeed, rotationSpeed};
}

wpi::cmd::CommandPtr SubDrivebase::JoystickDrive(wpi::cmd::CommandXboxController& controller,
  bool fieldOriented, double speedScaling, double rotationScaling) {
  return Drive(
    [this, speedScaling, rotationScaling, &controller] {
      auto velocities = CalcJoystickVelocities(controller);
      velocities.vx = velocities.vx * speedScaling;
      velocities.vy = velocities.vy * speedScaling;
      velocities.omega = velocities.omega * rotationScaling;
      return wpi::math::ChassisVelocities{velocities.vx, velocities.vy, velocities.omega};
    },
    fieldOriented);
}

/* aligns to an a arbitrary angle while allowing joystick driving */
wpi::cmd::CommandPtr SubDrivebase::JoystickDriveWithAngle(
  wpi::cmd::CommandXboxController& controller, const std::function<wpi::units::degree_t()>& target,
  double speedScaling) {
  return Drive(
    [this, &controller, target, speedScaling] {
      wpi::units::angle::degree_t currentAngle = GetGyroAngle(true).Degrees();
      wpi::units::turns_per_second_t rotationSpeed = CalcRotateSpeed(currentAngle, target());
      wpi::math::ChassisVelocities joystickVels = CalcJoystickVelocities(controller);

      joystickVels.vx *= speedScaling;
      joystickVels.vy *= speedScaling;
      return wpi::math::ChassisVelocities(joystickVels.vx, joystickVels.vy, rotationSpeed);
    },
    true);
}

// Special

wpi::cmd::CommandPtr SubDrivebase::CharacteriseWheels() {
  static wpi::units::radian_t prevGyroAngle = 0_rad;
  static wpi::units::radian_t gyroAccumulator = 0_rad;
  static wpi::units::radian_t fRinitialWheelDistance = 0_rad;
  static wpi::units::radian_t fLinitialWheelDistance = 0_rad;
  static wpi::units::radian_t bRinitialWheelDistance = 0_rad;
  static wpi::units::radian_t bLinitialWheelDistance = 0_rad;
  static auto limiter =
    wpi::math::SlewRateLimiter<wpi::units::degrees_per_second>{240_deg_per_s / 10_s};
  static wpi::units::meter_t drivebaseRadius = drivebaseConfig::FL_POSITION.Norm();

  return RunOnce([this] {
    prevGyroAngle = GetGyroAngle().Radians();
    gyroAccumulator = 0_rad;
    fRinitialWheelDistance = _frontRight.GetDrivenRotations();
    fLinitialWheelDistance = _frontLeft.GetDrivenRotations();
    bRinitialWheelDistance = _backRight.GetDrivenRotations();
    bLinitialWheelDistance = _backLeft.GetDrivenRotations();
    limiter.Reset(0_deg_per_s);
    logger::Log("Drivebase/WheelCharacterisation/drivebaseRadius", drivebaseRadius);
  })
    .AndThen(Drive(
      [] {
        auto speed = limiter.Calculate(100_deg_per_s);
        return wpi::math::ChassisVelocities{0_mps, 0_mps, speed};
      },
      false))
    .AlongWith(wpi::cmd::Wait(1_s).AndThen(wpi::cmd::Run([this] {
      wpi::units::radian_t curGyroAngle = GetGyroAngle().Radians();
      gyroAccumulator = gyroAccumulator + wpi::math::AngleModulus((prevGyroAngle - curGyroAngle));
      prevGyroAngle = curGyroAngle;
      logger::Log("Drivebase/WheelCharacterisation/gyroAccumulator", gyroAccumulator);
      logger::Log("Drivebase/WheelCharacterisation/curGyroAngle", curGyroAngle);
      logger::Log("Drivebase/WheelCharacterisation/prevGyroAngle", prevGyroAngle);

      wpi::units::radian_t fRfinalWheelDistance = _frontRight.GetDrivenRotations();
      wpi::units::radian_t fLfinalWheelDistance = _frontLeft.GetDrivenRotations();
      wpi::units::radian_t bRfinalWheelDistance = _backRight.GetDrivenRotations();
      wpi::units::radian_t bLfinalWheelDistance = _backLeft.GetDrivenRotations();

      wpi::units::radian_t fRdelta =
        wpi::units::math::abs(fRfinalWheelDistance - fRinitialWheelDistance);
      wpi::units::radian_t fLdelta =
        wpi::units::math::abs(fLfinalWheelDistance - fLinitialWheelDistance);
      wpi::units::radian_t bRdelta =
        wpi::units::math::abs(bRfinalWheelDistance - bRinitialWheelDistance);
      wpi::units::radian_t bLdelta =
        wpi::units::math::abs(bLfinalWheelDistance - bLinitialWheelDistance);

      wpi::units::radian_t avgWheelDelta = (fRdelta + fLdelta + bRdelta + bLdelta) / 4.0;
      wpi::units::meter_t calcedWheelRadius = ((gyroAccumulator * drivebaseRadius) / avgWheelDelta);

      logger::Log("Drivebase/WheelCharacterisation/calcedWheelRadius", calcedWheelRadius);
      logger::Log("Drivebase/WheelCharacterisation/avgWheelDelta", avgWheelDelta);

      logger::Log("Drivebase/WheelCharacterisation/fLdelta", fLdelta);
      logger::Log("Drivebase/WheelCharacterisation/fRdelta", fRdelta);
      logger::Log("Drivebase/WheelCharacterisation/bLdelta", bLdelta);
      logger::Log("Drivebase/WheelCharacterisation/bRdelta", bRdelta);
    })));
}

void SubDrivebase::SetPose(wpi::math::Pose2d pose) {
  auto positions = GetSwervePositions();

  auto alliance = wpi::MatchState::GetAlliance();
  if (alliance.value_or(wpi::Alliance::BLUE) == wpi::Alliance::BLUE) {
    ResetGyroHeading(pose.Rotation().Degrees());
  } else {
    ResetGyroHeading(pose.Rotation().Degrees() - 180_deg);
  }

  PoseHandler::GetInstance().SetPose(pose, positions);
}