#include "subsystems/SubDrivebase.h"

#include "utilities/ICGeometry.h"
#include "utilities/PoseHandler.h"
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/hal/DriverStationTypes.hpp>
#include <wpi/math/geometry/Translation2d.hpp>

#include <algorithm>
#include <box2d/box2d.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <filesystem>
#include <stdexcept>

#include "ArenaTest.h"
#include "devices/DeviceRegistry.h"
#include "simulation/detail/ArenaAccess.h"

namespace {
using Catch::Matchers::WithinAbs;

constexpr std::uint64_t MOTOR_SETTLE_TICKS = 25;
constexpr std::uint64_t STEERING_SETTLE_TICKS = 25;
constexpr std::uint64_t POSE_RESET_SETTLE_TICKS = 2;

void RefreshDeviceReports() {
  ctre::phoenix6::BaseStatusSignal::WaitForAll(100_ms, devices::registry::MakePhoenixSignalList());
  devices::registry::UpdateAllReports();
}

class SimDrivebaseTest : public simulation::ArenaTest {
 protected:
  SimDrivebaseTest() {
    _arena.ConfigureBounds({{0_m, 0_m}, {icGeometry::FIELD_LENGTH, icGeometry::FIELD_WIDTH}, {}});
    _drivebase = &SubDrivebase::GetInstance();
    _drivebase->RemoveDefaultCommand();
    PoseHandler::GetInstance().Initialize(_drivebase->GetSwervePositions());
    wpi::cmd::CommandScheduler::GetInstance().UnregisterSubsystem(_drivebase);
    wpi::cmd::CommandScheduler::GetInstance().RegisterSubsystem(_drivebase);
  }

  ~SimDrivebaseTest() { _session.Shutdown(); }

  void Step() {
    _session.Step([&] {
      RefreshDeviceReports();
      devices::registry::ApplyAllTunes();
      wpi::cmd::CommandScheduler::GetInstance().Run();
      const auto measured = _drivebase->GetChassisVelocities(false);
      const auto fieldVelocity =
        measured.ToFieldRelative(PoseHandler::GetInstance().GetSimPose().Rotation());
      _measuredTravel = _measuredTravel + wpi::math::Translation2d{
                                            fieldVelocity.vx * simulation::SimArena::ROBOT_PERIOD,
                                            fieldVelocity.vy * simulation::SimArena::ROBOT_PERIOD};
      _measuredRotation += measured.omega * simulation::SimArena::ROBOT_PERIOD;
      _lastMeasuredVelocity = fieldVelocity;
      _arena.Step();
    });
  }

  void StepTicks(std::uint64_t ticks) {
    for (std::uint64_t tick = 0; tick < ticks; ++tick) {
      Step();
    }
  }

  void DriveFor(wpi::math::ChassisVelocities velocity, std::uint64_t ticks) {
    auto command = _drivebase->Drive([velocity] { return velocity; }, false);
    wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
    StepTicks(ticks);
    command.Cancel();
  }

  SubDrivebase* _drivebase = nullptr;
  wpi::math::Translation2d _measuredTravel;
  wpi::units::radian_t _measuredRotation{0};
  wpi::math::ChassisVelocities _lastMeasuredVelocity;
};
}  // namespace

TEST_CASE_METHOD(SimDrivebaseTest, "Drivebase follows measured module motion using world heading",
  "[SimDrivebase]") {
  auto& drivebase = *_drivebase;
  drivebase.SetPose({3_m, 2_m, 90_deg});
  DriveFor({1_mps, 0_mps, 0_deg_per_s}, 51);

  const auto state = PoseHandler::GetInstance().GetSimState();
  CHECK(_measuredTravel.Y() > 0.5_m);
  CHECK_THAT(state.pose.X().value(), WithinAbs(3.0 + _measuredTravel.X().value(), 0.001));
  CHECK_THAT(state.pose.Y().value(), WithinAbs(2.0 + _measuredTravel.Y().value(), 0.001));
  CHECK_THAT(state.velocity.vx.value(), WithinAbs(_lastMeasuredVelocity.vx.value(), 0.001));
  CHECK_THAT(state.velocity.vy.value(), WithinAbs(_lastMeasuredVelocity.vy.value(), 0.001));
  CHECK(PoseHandler::GetInstance().GetSimPose() == state.pose);

  wpi::sim::DriverStationSim::SetEnabled(false);
  Step();
  CHECK_THAT(PoseHandler::GetInstance().GetSimState().velocity.vy.value(), WithinAbs(0.0, 0.01));

  drivebase.SetPose({4_m, 3_m, 25_deg});
  CHECK_THAT(PoseHandler::GetInstance().GetSimState().pose.X().value(), WithinAbs(4.0, 0.001));
  CHECK_THROWS_AS(drivebase.SetPose({0_m, 3_m, 0_deg}), std::invalid_argument);
  CHECK_THAT(PoseHandler::GetInstance().GetSimState().pose.X().value(), WithinAbs(4.0, 0.001));
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Drivebase stays inside a wall under sustained drive", "[SimDrivebase]") {
  auto& drivebase = *_drivebase;
  drivebase.SetPose({1.5_m, 3_m, 0_deg});
  static constexpr auto DRIVE_SPEED = 4_mps;
  auto command = drivebase.Drive(
    [] { return wpi::math::ChassisVelocities{-DRIVE_SPEED, 0_mps, 0_deg_per_s}; }, false);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  auto minimumX = PoseHandler::GetInstance().GetSimState().pose.X();
  auto settledX = minimumX;
  auto settledMinimumX = minimumX;
  for (int tick = 0; tick < 250; ++tick) {
    Step();
    const auto x = PoseHandler::GetInstance().GetSimState().pose.X();
    minimumX = std::min(minimumX, x);
    if (tick == 149) {
      settledX = x;
    }
    if (tick >= 149) {
      settledMinimumX = std::min(settledMinimumX, x);
    }
  }
  command.Cancel();
  const auto contact = PoseHandler::GetInstance().GetSimState();
  // Box2D can discover the new contact on the next tick, then resolve the overlap.
  constexpr auto IMPACT_TRAVEL = DRIVE_SPEED * simulation::SimArena::ROBOT_PERIOD;
  CHECK(minimumX.value() > (drivebaseConfig::CENTRE_TO_BUMPER_EDGE - IMPACT_TRAVEL).value());
  CHECK(settledMinimumX.value() > (drivebaseConfig::CENTRE_TO_BUMPER_EDGE - 15_mm).value());
  CHECK_THAT(
    contact.pose.X().value(), WithinAbs(drivebaseConfig::CENTRE_TO_BUMPER_EDGE.value(), 0.015));
  CHECK_THAT(contact.pose.X().value(), WithinAbs(settledX.value(), 0.005));
  // The solver can push the robot away while correcting contact overlap.
  CHECK(contact.velocity.vx.value() >= -0.05);
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "A glancing wall collision deflects drivebase velocity", "[SimDrivebase]") {
  auto& drivebase = *_drivebase;
  drivebase.SetPose({0.75_m, 2_m, 0_deg});
  DriveFor({-1_mps, 2_mps, 0_deg_per_s}, 51);

  const auto contact = PoseHandler::GetInstance().GetSimState();
  CHECK_THAT(
    contact.pose.X().value(), WithinAbs(drivebaseConfig::CENTRE_TO_BUMPER_EDGE.value(), 0.025));
  CHECK(contact.pose.Y() > 3_m);
  CHECK_THAT(contact.velocity.vx.value(), WithinAbs(0.0, 0.1));
  CHECK(contact.velocity.vy > 1_mps);
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Drive-to-pose always uses the estimated pose", "[SimDrivebase]") {
  auto& drivebase = *_drivebase;
  drivebase.SetPose({4_m, 3_m, 0_deg});
  const auto truth = PoseHandler::GetInstance().GetSimState().pose;
  PoseHandler::GetInstance().SetPose({6_m, 3_m, 0_deg}, drivebase.GetSwervePositions());

  CHECK_FALSE(drivebase.IsAtPose(truth));
  auto command = drivebase.DriveToPose([truth] { return truth; });
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  Step();
  CHECK(command.IsScheduled());
  command.Cancel();
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Simulated gyro follows physics yaw on a level field", "[SimDrivebase]") {
  auto& drivebase = *_drivebase;
  DriveFor({0_mps, 0_mps, 90_deg_per_s}, 51);
  const auto yaw = PoseHandler::GetInstance().GetSimState().pose.Rotation();
  CHECK(wpi::units::math::abs(_measuredRotation) > 30_deg);
  REQUIRE_THAT(
    (yaw - wpi::math::Rotation2d{_measuredRotation}).Degrees().value(), WithinAbs(0.0, 0.01));

  // The device registry reads Phoenix signals on the loop after simulation publishes them.
  drivebase.SimulationPeriodic();
  RefreshDeviceReports();
  CHECK_THAT((drivebase.GetGyroAngle() - yaw).Degrees().value(), WithinAbs(0.0, 1.0));
  CHECK_THAT(drivebase.GetPitch().value(), WithinAbs(0.0, 0.01));
  CHECK_THAT(drivebase.GetRoll().value(), WithinAbs(0.0, 0.01));
}

TEST_CASE_METHOD(SimDrivebaseTest, "Absolute gyro simulation preserves continuous yaw and tilt",
  "[SimDrivebase]") {
  devices::ICPigeon2 gyro{"RelativeGyroTest", can0::PORT, 47, {}};
  gyro.SetSimOrientation(170_deg, 3_deg, 4_deg);
  RefreshDeviceReports();
  const auto pitch = gyro.GetPitch();
  const auto roll = gyro.GetRoll();
  gyro.SetSimOrientation(-160_deg, 3_deg, 4_deg);
  RefreshDeviceReports();
  CHECK_THAT(gyro.GetYaw().value(), WithinAbs(200.0, 0.01));
  CHECK(gyro.GetPitch() == pitch);
  CHECK(gyro.GetRoll() == roll);
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Replay restores the live simulation startup estimate", "[SimDrivebase]") {
  const auto filePath =
    (std::filesystem::temp_directory_path() / "SimDrivebaseStartupPose.wpilog").string();
  auto& poseHandler = PoseHandler::GetInstance();
  auto& drivebase = *_drivebase;
  const auto livePose = poseHandler.GetPose();
  REQUIRE(livePose.X() == icGeometry::FIELD_LENGTH / 2);
  REQUIRE(livePose.Y() == icGeometry::FIELD_WIDTH / 2);
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    wpi::log::IntegerLogEntry{log, logging::backends::LOOP_TIMESTAMP_PATH}.Append(20000);
    log.Flush();
  }
  poseHandler.SetPose({2_m, 2_m, 90_deg}, drivebase.GetSwervePositions());
  _arena.Shutdown();

  replay::Start(filePath);
  struct StopReplay {
    ~StopReplay() { replay::Stop(); }
  } stopReplay;
  replay::ReadNextLoop();
  poseHandler.Initialize(_drivebase->GetSwervePositions());
  CHECK(poseHandler.GetPose() == livePose);
  CHECK_FALSE(simulation::SimArena::HasActive());
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Pose reset and odometry agree on both alliances", "[SimDrivebase]") {
  const auto station =
    GENERATE(wpi::hal::AllianceStationID::BLUE_1, wpi::hal::AllianceStationID::RED_1);
  wpi::sim::DriverStationSim::SetAllianceStationId(station);
  wpi::sim::DriverStationSim::NotifyNewData();
  auto& drivebase = *_drivebase;
  // The singleton's motors can still be slowing down from the previous test.
  DriveFor({}, MOTOR_SETTLE_TICKS);
  const wpi::math::Pose2d pose{4_m, 3_m, 35_deg};
  drivebase.SetPose(pose);
  drivebase.SimulationPeriodic();
  RefreshDeviceReports();
  drivebase.UpdateOdometry();
  CHECK_THAT((drivebase.GetGyroAngle() - pose.Rotation()).Degrees().value(), WithinAbs(0.0, 0.1));
  const auto estimated = PoseHandler::GetInstance().GetPose();
  CHECK_THAT(estimated.X().value(), WithinAbs(pose.X().value(), 0.01));
  CHECK_THAT(estimated.Y().value(), WithinAbs(pose.Y().value(), 0.01));
  CHECK_THAT((estimated.Rotation() - pose.Rotation()).Degrees().value(), WithinAbs(0.0, 0.1));
  CHECK_THAT(
    (PoseHandler::GetInstance().GetSimPose().Rotation() - estimated.Rotation()).Degrees().value(),
    WithinAbs(0.0, 0.1));
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Field-relative driving follows each alliance's field axes", "[SimDrivebase]") {
  const auto station =
    GENERATE(wpi::hal::AllianceStationID::BLUE_1, wpi::hal::AllianceStationID::RED_1);
  const bool alongX = GENERATE(true, false);
  CAPTURE(station, alongX);
  wpi::sim::DriverStationSim::SetAllianceStationId(station);
  wpi::sim::DriverStationSim::NotifyNewData();
  auto& drivebase = *_drivebase;
  DriveFor({}, MOTOR_SETTLE_TICKS);
  const wpi::math::Pose2d start{4_m, 3_m, 35_deg};
  drivebase.SetPose(start);
  StepTicks(POSE_RESET_SETTLE_TICKS);

  const wpi::math::ChassisVelocities request{
    alongX ? 1_mps : 0_mps, alongX ? 0_mps : 1_mps, 0_deg_per_s};
  auto command = drivebase.Drive([request] { return request; }, true);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  StepTicks(STEERING_SETTLE_TICKS);
  const auto settledPose = PoseHandler::GetInstance().GetSimPose();
  StepTicks(51);
  command.Cancel();

  const auto state = PoseHandler::GetInstance().GetSimState();
  const auto travel = state.pose.Translation() - settledPose.Translation();
  const auto velocity = drivebase.GetChassisVelocities();
  const double direction = station == wpi::hal::AllianceStationID::RED_1 ? -1.0 : 1.0;
  CHECK((alongX ? travel.X() : travel.Y()).value() * direction > 0.5);
  CHECK_THAT((alongX ? travel.Y() : travel.X()).value(), WithinAbs(0.0, 0.05));
  CHECK((alongX ? velocity.vx : velocity.vy).value() * direction > 0.5);
  CHECK_THAT(velocity.vx.value(), WithinAbs(state.velocity.vx.value(), 0.01));
  CHECK_THAT(velocity.vy.value(), WithinAbs(state.velocity.vy.value(), 0.01));
  CHECK_THAT(
    (state.pose.Rotation() - settledPose.Rotation()).Degrees().value(), WithinAbs(0.0, 1.0));
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Pose handler replaces and removes its own simulation body", "[SimDrivebase]") {
  const auto world = simulation::detail::ArenaAccess::GetWorld(_arena);
  const auto originalCount = b2World_GetCounters(world).bodyCount;
  {
    PoseHandler poses;
    const auto positions = _drivebase->GetSwervePositions();
    poses.Initialize(positions);
    CHECK(b2World_GetCounters(world).bodyCount == originalCount + 1);
    poses.ResetSimPose({2_m, 2_m, 45_deg});
    poses.Initialize(positions);
    CHECK(b2World_GetCounters(world).bodyCount == originalCount + 1);
    CHECK(poses.GetPose().X() == icGeometry::FIELD_LENGTH / 2);
    CHECK_THAT(poses.GetSimPose().X().value(), WithinAbs(poses.GetPose().X().value(), 1e-6));
    CHECK_THAT(poses.GetSimPose().Y().value(), WithinAbs(poses.GetPose().Y().value(), 1e-6));
    CHECK_THAT(poses.GetSimPose().Rotation().Degrees().value(), WithinAbs(0.0, 1e-6));
  }
  CHECK(b2World_GetCounters(world).bodyCount == originalCount);
}
