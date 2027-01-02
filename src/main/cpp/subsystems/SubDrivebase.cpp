#include "subsystems/SubDrivebase.h"

#include "utilities/ICGeometry.h"
#include "utilities/PoseHandler.h"
#include "utilities/replay/Replay.h"

#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/framework/RobotBase.hpp>
#include <wpi/system/Timer.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

#include "simulation/RebuiltField.h"
#include "simulation/SimArena.h"
#include "wpi/driverstation/internal/DriverStationBackend.hpp"
namespace {
// Approximates a turret that receives delayed targets and takes time to turn.
struct Turret {
  static constexpr double DT = .02, MAX_RATE = 3., MAX_ACCELERATION = 12.;
  double angle = 0, rate = 0, error = 0;
  int idleTicks = 1000, sample = 0;
  std::array<double, 6> bearings{};

  void Update(double bearing, double chassisYaw, double chassisRate = 0) {
    if (sample == 0)
      bearings.fill(bearing);
    // Reuse the target from six ticks ago to model a 120 ms aiming delay.
    const auto index = sample++ % bearings.size();
    const double delayed = bearings[index];
    bearings[index] = bearing;
    // Subtract chassis rotation, then limit the turret's speed and acceleration.
    const double target = std::remainder(delayed - chassisYaw - angle, 2 * std::numbers::pi);
    const double requested = std::clamp(target / .12 - chassisRate, -MAX_RATE, MAX_RATE);
    rate += std::clamp(requested - rate, -MAX_ACCELERATION * DT, MAX_ACCELERATION * DT);
    angle = std::remainder(angle + rate * DT, 2 * std::numbers::pi);
    error = std::remainder(bearing - chassisYaw - angle, 2 * std::numbers::pi);
    ++idleTicks;
  }

  // Start a burst only when aimed; keep it going while shots are less than 0.7 s apart.
  bool CanFire() const { return idleTicks < 35 || std::abs(error) < .025; }
};

}  // namespace
SubDrivebase::SubDrivebase(PoseSource poseSource) : _poseSource{poseSource} {
  _rotationP2pController.EnableContinuousInput(-0.5, 0.5);
  constexpr std::string_view INITIAL_POSE_FIELD = "initialEstimatedPose";
  if (wpi::RobotBase::IsReal() || replay::IsActive()) {
    if (poseSource == PoseSource::SIM_WORLD) {
      throw std::logic_error("SubDrivebase: world pose requires live simulation");
    }
    if (replay::IsActive()) {
      const auto initialPose = replay::ReadNumberArrayField("Drivebase", INITIAL_POSE_FIELD);
      if (initialPose && initialPose->size() == 3) {
        PoseHandler::GetInstance().SetPose(
          {wpi::units::meter_t{(*initialPose)[0]}, wpi::units::meter_t{(*initialPose)[1]},
            wpi::units::radian_t{(*initialPose)[2]}},
          GetSwervePositions());
      }
    } else {
      // Hardware starts with the estimator's defaults, so there is no pose reset to replay.
      _telemetry.Log(INITIAL_POSE_FIELD, std::span<const double>{});
    }
    return;
  }

  constexpr auto BUMPER_WIDTH = 2 * drivebaseConfig::CENTRE_TO_BUMPER_EDGE;
  constexpr wpi::units::kilogram_t SIM_ROBOT_MASS{55};
  const wpi::math::Pose2d spawn{icGeometry::FIELD_LENGTH / 2, icGeometry::FIELD_WIDTH / 2, 0_deg};
  auto& poseHandler = PoseHandler::GetInstance();
  _simBody = simulation::SimArena::GetInstance().CreateBody(
    {.footprint = simulation::BoxFootprint{BUMPER_WIDTH, BUMPER_WIDTH},
      .mass = SIM_ROBOT_MASS,
      .material = {},
      .layer = simulation::CollisionLayer::ROBOT},
    spawn);
  poseHandler._simBody = _simBody;
  poseHandler.SetPose(spawn, GetSwervePositions());
  const std::array initialPose{
    spawn.X().value(), spawn.Y().value(), spawn.Rotation().Radians().value()};
  _telemetry.Log(INITIAL_POSE_FIELD, std::span<const double>{initialPose});
}

SubDrivebase::~SubDrivebase() {
  if (simulation::SimArena::HasActive()) {
    auto& arena = simulation::SimArena::GetInstance();
    if (arena.IsBodyValid(_simBody)) {
      arena.RemoveBody(_simBody);
    }
  }
}

ctre::phoenix6::configs::Pigeon2Configuration SubDrivebase::MakeGyroConfig() {
  ctre::phoenix6::configs::Pigeon2Configuration gyroConfig;
  gyroConfig.MountPose.MountPosePitch = 0_deg;
  gyroConfig.MountPose.MountPoseRoll = 0_deg;
  gyroConfig.MountPose.MountPoseYaw = 0_deg;
  return gyroConfig;
}

void SubDrivebase::Periodic() {
  auto loopStart = wpi::Timer::GetMonotonicTimestamp();

  Log();
  UpdateOdometry();

  _telemetry.Log("loopTime", wpi::Timer::GetMonotonicTimestamp() - loopStart);
}

void SubDrivebase::SimulationPeriodic() {
  if (replay::IsActive()) {
    return;
  }
  using simulation::SimArena;
  _frontLeft.UpdateSim(SimArena::ROBOT_PERIOD);
  _frontRight.UpdateSim(SimArena::ROBOT_PERIOD);
  _backLeft.UpdateSim(SimArena::ROBOT_PERIOD);
  _backRight.UpdateSim(SimArena::ROBOT_PERIOD);

  // Read the last completed physics step. The arena applies this loop's request later.
  const auto state = GetSimState();
  const auto projected = SimArena::GetInstance().Project(state.pose);
  _gyro.SetSimOrientation(
    state.pose.Rotation(), projected.Rotation().Y(), projected.Rotation().X());
  _telemetry.Log("simPose", state.pose);
  _telemetry.Log("simFieldRelativeVelocities", state.velocity);
  // Ignore the stored drive request while the robot is disabled.
  const auto driveVelocity =
    wpi::RobotState::IsEnabled() ? _simDriveVelocity : wpi::math::ChassisVelocities{};
  // The field's traction and slope model needs motion in field coordinates.
  const auto yaw = state.pose.Rotation();
  const wpi::math::ChassisVelocities fieldVelocity{
    driveVelocity.vx * yaw.Cos() - driveVelocity.vy * yaw.Sin(),
    driveVelocity.vx * yaw.Sin() + driveVelocity.vy * yaw.Cos(), driveVelocity.omega};
  simulation::ApplyRebuiltDrive(
    SimArena::GetInstance(), _simBody, fieldVelocity, wpi::RobotState::IsEnabled());
  _telemetry.Log("simPose3d", projected);
  // Local demo controls: button 1 collects up to 40 Fuel; button 2 requests shooting.
  static const simulation::Intake intake{
    {wpi::units::meter_t{0.59}, wpi::units::meter_t{0}, wpi::units::degree_t{0}},
    {wpi::units::meter_t{0.30}, wpi::units::meter_t{0.98}}, {{"Fuel", 40}}, 40, 3, 5};
  const auto simButtons = wpi::internal::DriverStationBackend::GetStickButtons(0);
  if (wpi::RobotState::IsEnabled() && (simButtons & 1))
    SimArena::GetInstance().Collect(_simBody, intake);
  static Turret simTurret;
  static int simShotTick = 0;
  // Allow one shot every six ticks (120 ms), aiming at the hub in this half of the field.
  simShotTick = (simShotTick + 1) % 6;
  const double hubX = state.pose.X().value() < 8.2705 ? 4.626 : 11.915;
  constexpr double hubY = 4.0345, flight = 1.12;
  // Include the robot's height and tilt when locating the shooter's exit on the field.
  const auto muzzle = projected.TransformBy(
    wpi::math::Transform3d{wpi::math::Translation3d{wpi::units::meter_t{-0.14},
                             wpi::units::meter_t{-0.14}, wpi::units::meter_t{0.50}},
      wpi::math::Rotation3d{}});
  // Fuel inherits motion from driving and from the muzzle swinging around the robot centre.
  const double omega = state.velocity.omega.value();
  const double motionX = state.velocity.vx.value() - omega * (muzzle.Y() - state.pose.Y()).value();
  const double motionY = state.velocity.vy.value() + omega * (muzzle.X() - state.pose.X()).value();
  // Aim against that inherited motion so Fuel reaches the hub after the chosen flight time.
  const double vx = (hubX - muzzle.X().value()) / flight - motionX;
  const double vy = (hubY - muzzle.Y().value()) / flight - motionY;
  simTurret.Update(std::atan2(vy, vx), yaw.Radians().value(), omega);
  if (wpi::RobotState::IsEnabled() && (simButtons & 2) && simShotTick == 0 && simTurret.CanFire()) {
    const double speed = std::hypot(vx, vy);
    // Launch along the turret's actual heading, so tracking error can cause a miss.
    const double shotYaw = yaw.Radians().value() + simTurret.angle;
    // Add chassis motion back; choose upward speed to reach the 1.8288 m opening under gravity.
    const simulation::FlightVelocity velocity{
      wpi::units::meters_per_second_t{speed * std::cos(shotYaw) + motionX},
      wpi::units::meters_per_second_t{speed * std::sin(shotYaw) + motionY},
      wpi::units::meters_per_second_t{
        (1.8288 - muzzle.Z().value()) / flight + 9.80665 * flight / 2}};
    if (SimArena::GetInstance().Launch(_simBody, "Fuel", muzzle, velocity))
      simTurret.idleTicks = 0;
  }
  // Only loose Fuel belongs in the field view; held Fuel is logged as an inventory count.
  std::vector<wpi::math::Pose3d> fuelPoses;
  for (const auto& piece : SimArena::GetInstance().GetPieces()) {
    if (piece.state == simulation::PieceState::Grounded ||
        piece.state == simulation::PieceState::Airborne)
      fuelPoses.push_back(piece.pose);
  }
  _telemetry.Log("simFuel", std::span<const wpi::math::Pose3d>{fuelPoses});
  _telemetry.Log(
    "simFuelHeld", static_cast<int>(SimArena::GetInstance().CountHeld(_simBody, "Fuel")));
}

// Commands

void SubDrivebase::Log() {
  // Gyro
  _telemetry.Log("Gyro/roll", GetRoll());
  _telemetry.Log("Gyro/pitch", GetPitch());
  _telemetry.Log("Gyro/approxTiltMagnitude", GetApproxTiltMagnitude());

  // Velocities
  _telemetry.Log("velocity", GetVelocity());
  _telemetry.Log("desiredFieldRelativeVelocities", GetDesiredChassisVelocities());
  _telemetry.Log("fieldRelativeVelocities", GetChassisVelocities());

  // Swerve module velocities
  const std::array moduleVelocities{_frontLeft.GetVelocity(), _frontRight.GetVelocity(),
    _backLeft.GetVelocity(), _backRight.GetVelocity()};
  _telemetry.Log(
    "moduleVelocities", std::span<const wpi::math::SwerveModuleVelocity>{moduleVelocities});
  const std::array canCoderModuleVelocities{_frontLeft.GetVelocityWithCanCoderAngle(),
    _frontRight.GetVelocityWithCanCoderAngle(), _backLeft.GetVelocityWithCanCoderAngle(),
    _backRight.GetVelocityWithCanCoderAngle()};
  _telemetry.Log("canCoderModuleVelocities",
    std::span<const wpi::math::SwerveModuleVelocity>{canCoderModuleVelocities});

  // Logged every loop so the dashboard keeps showing the controllers' latest state.
  _telemetry.Log("P2P/rotationController", _rotationP2pController);
  _telemetry.Log("P2P/translationController", _translationP2pController);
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
    _telemetry.Log("ZeroRotation/startingAngle", startingAngleVal);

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
  _telemetry.Log("brakeMode", mode);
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
  moduleVelocities = wpi::math::SwerveDriveKinematics<4>::DesaturateWheelVelocities(
    moduleVelocities, _maxVelocity.Get());

  // Extract force feedforwards. With voltage feedforward off, the modules get no extra push.
  if (!_voltageFFEnabled.Get()) {
    xForceFeedforwards.reset();
    yForceFeedforwards.reset();
  }
  std::array<wpi::units::newton_t, 4> defaults{0_N, 0_N, 0_N, 0_N};
  auto [flXForce, frXForce, blXForce, brXForce] = xForceFeedforwards.value_or(defaults);
  auto [flYForce, frYForce, blYForce, brYForce] = yForceFeedforwards.value_or(defaults);

  // Sending targets to modules
  _telemetry.Log("desiredModuleVelocities", moduleVelocities);
  auto [fl, fr, bl, br] = moduleVelocities;
  if (_simBody != simulation::BodyHandle{}) {
    // Use the target after wheel speed limits and before the modules correct steering error.
    _simDriveVelocity = _kinematics.ToChassisVelocities(fl, fr, bl, br);
  }
  _frontLeft.SetDesiredVelocity(fl, flXForce, flYForce);
  _frontRight.SetDesiredVelocity(fr, frXForce, frYForce);
  _backLeft.SetDesiredVelocity(bl, blXForce, blYForce);
  _backRight.SetDesiredVelocity(br, brXForce, brYForce);
}

wpi::cmd::CommandPtr SubDrivebase::Drive(
  const std::function<wpi::math::ChassisVelocities()>& velocities, bool fieldOriented) {
  return Run([this, velocities, fieldOriented] {
    Drive(velocities(), fieldOriented);
  }).FinallyDo([this] { Drive({0_mps, 0_mps, 0_deg_per_s}, false); });
}

wpi::cmd::CommandPtr SubDrivebase::LockWheelsInXShape() {
  return Run([this] {
    _simDriveVelocity = {};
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
  return _gyro.GetPitch();
}

wpi::units::degree_t SubDrivebase::GetRoll() {
  return _gyro.GetRoll();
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

simulation::PlanarBodyState SubDrivebase::GetSimState() const {
  if (!simulation::SimArena::HasActive()) {
    throw std::logic_error("SubDrivebase: simulation state needs an active arena");
  }
  return simulation::SimArena::GetInstance().GetBodyState(_simBody);
}

wpi::math::Pose2d SubDrivebase::GetCommandPose() {
  if (_poseSource == PoseSource::SIM_WORLD) {
    return GetSimState().pose;
  }
  return {PoseHandler::GetInstance().GetPose().Translation(), GetGyroAngle(true)};
}

wpi::units::degrees_per_second_t SubDrivebase::GetDesiredAngularVelocity() {
  auto velocities = _kinematics.ToChassisVelocities(_frontLeft.GetDesiredVelocity(),
    _frontRight.GetDesiredVelocity(), _backLeft.GetDesiredVelocity(),
    _backRight.GetDesiredVelocity());
  return velocities.omega;
}

wpi::units::turns_per_second_t SubDrivebase::CalcRotateSpeed(
  wpi::units::turn_t currentAngle, wpi::units::turn_t targetAngle) {
  auto omega =
    _rotationP2pController.Calculate(currentAngle.value(), targetAngle.value()) * 1_rad_per_s;
  return omega;
}

wpi::units::degree_t SubDrivebase::GetRotationError() {
  wpi::units::degree_t error = wpi::units::turn_t(_rotationP2pController.GetError());
  _telemetry.Log("rotationError", error);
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

  wpi::math::Pose2d currentPose = GetCommandPose();
  wpi::units::meter_t currentXMeters = currentPose.X();
  wpi::units::meter_t currentYMeters = currentPose.Y();
  wpi::units::turn_t currentRotation =
    wpi::math::InputModulus(currentPose.Rotation().Degrees(), -180_deg, 180_deg);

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

  wpi::math::ChassisVelocities calculatedVelocities{xSpeed, ySpeed, rotationSpeed};
  _telemetry.Log("DriveToPose/calculatedVelocities", calculatedVelocities);
  _telemetry.Log("DriveToPose/targetPose", targetPose);
  _telemetry.Log(
    "DriveToPose/currentPose", wpi::math::Pose2d{currentXMeters, currentYMeters, currentRotation});
  return calculatedVelocities;
}

bool SubDrivebase::IsAtPose(wpi::math::Pose2d pose, wpi::units::meter_t posErrorTolerance,
  wpi::units::degree_t rotErrorTolerance) {
  auto currentPose = GetCommandPose();
  auto rotError = currentPose.Rotation() - pose.Rotation();
  auto posError = currentPose.Translation().Distance(pose.Translation());

  _telemetry.Log("IsAtPose/currentPose", currentPose);
  _telemetry.Log("IsAtPose/targetPose", pose);
  _telemetry.Log("IsAtPose/rotationError", rotError.Degrees());
  _telemetry.Log("IsAtPose/positionError", posError);

  bool atPose = (wpi::units::math::abs(rotError.Degrees()) < rotErrorTolerance) &&
                (posError < posErrorTolerance);
  _telemetry.Log("IsAtPose/isAtPose", atPose);
  return atPose;
}

wpi::cmd::CommandPtr SubDrivebase::DriveToPose(const std::function<wpi::math::Pose2d()>& pose,
  double speedScaling, wpi::units::meter_t posErrorTolerance,
  wpi::units::degree_t rotErrorTolerance, bool flipForRedAlliance) {
  auto fieldRelativePose = [pose, flipForRedAlliance] {
    return flipForRedAlliance ? icGeometry::GetFieldRelativePose(pose()) : pose();
  };
  const bool useSensorHeading = _poseSource == PoseSource::SENSOR_ESTIMATE;

  return Drive(
    [this, fieldRelativePose, speedScaling, useSensorHeading] {
      auto velocity = CalcDriveToPoseVelocities(fieldRelativePose()) * speedScaling;
      if (!useSensorHeading) {
        auto heading = GetSimState().pose.Rotation();
        if (wpi::MatchState::GetAlliance() == wpi::Alliance::RED) {
          // The pose controller already expresses translation in the red driver's frame.
          heading = heading - 180_deg;
        }
        velocity = velocity.ToRobotRelative(heading);
      }
      return velocity;
    },
    useSensorHeading)
    .Until([this, fieldRelativePose, posErrorTolerance, rotErrorTolerance] {
      return IsAtPose(fieldRelativePose(), posErrorTolerance, rotErrorTolerance);
    });
}

wpi::math::ChassisVelocities SubDrivebase::CalcJoystickVelocities(
  wpi::cmd::CommandXboxController& controller) {
  double deadband = _joystickDeadband.Get();
  wpi::units::meters_per_second_t maxVelocity = _maxVelocity.Get();
  wpi::units::turns_per_second_t maxAngularVelocity = _maxAngularVelocity.Get();
  double maxJoystickAccel = _maxJoystickAccel.Get();
  double maxAngularJoystickAccel = _maxAngularJoystickAccel.Get();
  double translationExponent = _translationExponent.Get();
  double rotationExponent = _rotationExponent.Get();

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

  wpi::telemetry::TelemetryTable& scaling = _telemetry.GetTable("JoystickScaling");
  scaling.Log("rawTranslationY", rawTranslationY);
  scaling.Log("rawTranslationX", rawTranslationX);
  scaling.Log("rawTranslationR", rawTranslationR);
  scaling.Log("translationTheta", wpi::units::radian_t{translationTheta});
  scaling.Log("scaledTranslationR", scaledTranslationR);
  scaling.Log("scaledTranslationY", scaledTranslationY);
  scaling.Log("scaledTranslationX", scaledTranslationX);
  scaling.Log("rawRotation", rawRotation);
  scaling.Log("scaledRotation", scaledRotation);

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
    _telemetry.Log("WheelCharacterisation/drivebaseRadius", drivebaseRadius);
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
      wpi::telemetry::TelemetryTable& characterisation =
        _telemetry.GetTable("WheelCharacterisation");
      characterisation.Log("gyroAccumulator", gyroAccumulator);
      characterisation.Log("curGyroAngle", curGyroAngle);
      characterisation.Log("prevGyroAngle", prevGyroAngle);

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

      characterisation.Log("calculatedWheelRadius", calcedWheelRadius);
      characterisation.Log("avgWheelDelta", avgWheelDelta);
      characterisation.Log("frontLeftDelta", fLdelta);
      characterisation.Log("frontRightDelta", fRdelta);
      characterisation.Log("backLeftDelta", bLdelta);
      characterisation.Log("backRightDelta", bRdelta);
    })));
}

void SubDrivebase::SetPose(wpi::math::Pose2d pose) {
  if (!wpi::RobotBase::IsReal() && !replay::IsActive()) {
    // Move the physics body and publish its heading before resetting the gyro offset.
    simulation::SimArena::GetInstance().ResetBodyPose(_simBody, pose);
    _gyro.SetSimOrientation(GetSimState().pose.Rotation(), 0_deg, 0_deg);
  }
  auto positions = GetSwervePositions();

  auto alliance = wpi::MatchState::GetAlliance();
  if (alliance.value_or(wpi::Alliance::BLUE) == wpi::Alliance::BLUE) {
    ResetGyroHeading(pose.Rotation().Degrees());
  } else {
    ResetGyroHeading(pose.Rotation().Degrees() - 180_deg);
  }

  PoseHandler::GetInstance().SetPose(pose, positions);
}
