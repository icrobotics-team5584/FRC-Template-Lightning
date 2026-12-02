#include "subsystems/SubDrivebase.h"
#include "subsystems/SubVision.h"

#include "utilities/ICGeometry.h"
#include "utilities/PoseHandler.h"
#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/backend/DataLogTelemetryBackend.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>

#include "ArenaTest.h"
#include "devices/DeviceRegistry.h"

namespace {
using Catch::Matchers::WithinAbs;

class SimDrivebaseTest : public simulation::ArenaTest {
 protected:
  SimDrivebaseTest() {
    _arena.ConfigureBounds({{0_m, 0_m}, {icGeometry::FIELD_LENGTH, icGeometry::FIELD_WIDTH}, {}});
  }

  ~SimDrivebaseTest() { _session.Shutdown(); }

  void DriveFor(wpi::math::ChassisVelocities velocity, std::uint64_t ticks) {
    auto command = _drivebase->Drive([velocity] { return velocity; }, false);
    wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
    StepTicks(ticks);
    command.Cancel();
  }

  std::optional<SubDrivebase> _drivebase;
};
}  // namespace

TEST_CASE_METHOD(
  SimDrivebaseTest, "Drivebase moves in the arena using world heading", "[SimDrivebase]") {
  auto& drivebase = _drivebase.emplace();
  drivebase.SetPose({3_m, 2_m, 90_deg});
  DriveFor({1_mps, 0_mps, 0_deg_per_s}, 51);

  const auto state = drivebase.GetSimState();
  CHECK_THAT(state.pose.X().value(), WithinAbs(3.0, 0.01));
  CHECK_THAT(state.pose.Y().value(), WithinAbs(3.0, 0.03));
  CHECK_THAT(state.velocity.vx.value(), WithinAbs(0.0, 0.01));
  CHECK_THAT(state.velocity.vy.value(), WithinAbs(1.0, 0.01));
  CHECK(PoseHandler::GetInstance().GetSimPose() == state.pose);

  Step();
  CHECK_THAT(drivebase.GetSimState().velocity.vy.value(), WithinAbs(0.0, 0.01));

  drivebase.SetPose({4_m, 3_m, 25_deg});
  CHECK_THAT(drivebase.GetSimState().pose.X().value(), WithinAbs(4.0, 0.001));
  CHECK_THROWS_AS(drivebase.SetPose({0_m, 3_m, 0_deg}), std::invalid_argument);
  CHECK_THAT(drivebase.GetSimState().pose.X().value(), WithinAbs(4.0, 0.001));
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Drivebase stays inside a wall under sustained drive", "[SimDrivebase]") {
  auto& drivebase = _drivebase.emplace();
  drivebase.SetPose({1.5_m, 3_m, 0_deg});
  static constexpr auto DRIVE_SPEED = 4_mps;
  auto command = drivebase.Drive(
    [] { return wpi::math::ChassisVelocities{-DRIVE_SPEED, 0_mps, 0_deg_per_s}; }, false);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  auto minimumX = drivebase.GetSimState().pose.X();
  auto settledX = minimumX;
  auto settledMinimumX = minimumX;
  for (int tick = 0; tick < 250; ++tick) {
    Step();
    const auto x = drivebase.GetSimState().pose.X();
    minimumX = std::min(minimumX, x);
    if (tick == 149) {
      settledX = x;
    }
    if (tick >= 149) {
      settledMinimumX = std::min(settledMinimumX, x);
    }
  }
  command.Cancel();
  const auto contact = drivebase.GetSimState();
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
  auto& drivebase = _drivebase.emplace();
  drivebase.SetPose({0.75_m, 2_m, 0_deg});
  DriveFor({-1_mps, 2_mps, 0_deg_per_s}, 51);

  const auto contact = drivebase.GetSimState();
  CHECK_THAT(
    contact.pose.X().value(), WithinAbs(drivebaseConfig::CENTRE_TO_BUMPER_EDGE.value(), 0.025));
  CHECK(contact.pose.Y() > 3_m);
  CHECK_THAT(contact.velocity.vx.value(), WithinAbs(0.0, 0.1));
  CHECK(contact.velocity.vy > 1_mps);
}

TEST_CASE_METHOD(SimDrivebaseTest, "Drive-to-pose uses sensors by default and can use world truth",
  "[SimDrivebase]") {
  const bool useWorld = GENERATE(false, true);
  auto& drivebase =
    useWorld ? _drivebase.emplace(SubDrivebase::PoseSource::SIM_WORLD) : _drivebase.emplace();
  drivebase.SetPose({4_m, 3_m, 0_deg});
  const auto truth = drivebase.GetSimState().pose;
  PoseHandler::GetInstance().SetPose({6_m, 3_m, 0_deg}, drivebase.GetSwervePositions());

  CHECK(drivebase.IsAtPose(truth) == useWorld);
  auto command = drivebase.DriveToPose([truth] { return truth; });
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  Step();
  CHECK(command.IsScheduled() != useWorld);
  command.Cancel();
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Simulated gyro follows physics yaw on a level field", "[SimDrivebase]") {
  auto& drivebase = _drivebase.emplace();
  DriveFor({0_mps, 0_mps, 90_deg_per_s}, 51);
  const auto yaw = drivebase.GetSimState().pose.Rotation();
  REQUIRE_THAT(yaw.Degrees().value(), WithinAbs(90.0, 1.0));

  // The device registry reads Phoenix signals on the loop after simulation publishes them.
  drivebase.SimulationPeriodic();
  ctre::phoenix6::BaseStatusSignal::WaitForAll(100_ms, devices::registry::MakePhoenixSignalList());
  devices::registry::UpdateAllReports();
  CHECK_THAT((drivebase.GetGyroAngle() - yaw).Degrees().value(), WithinAbs(0.0, 1.0));
  CHECK_THAT(drivebase.GetPitch().value(), WithinAbs(0.0, 0.01));
  CHECK_THAT(drivebase.GetRoll().value(), WithinAbs(0.0, 0.01));
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Vision simulation receives exact world pose", "[SimDrivebase]") {
  auto& drivebase = _drivebase.emplace();
  SubVision vision;
  drivebase.SetPose({4_m, 3_m, 35_deg});
  PoseHandler::GetInstance().SetPose({6_m, 3_m, 0_deg}, drivebase.GetSwervePositions());

  vision.SimulationPeriodic();
  CHECK(vision.GetSimRobotPose() == drivebase.GetSimState().pose);
  CHECK(vision.GetSimRobotPose() != PoseHandler::GetInstance().GetPose());
}

TEST_CASE_METHOD(SimDrivebaseTest, "Relative gyro simulation preserves continuous yaw and tilt",
  "[SimDrivebase]") {
  devices::ICPigeon2 gyro{"RelativeGyroTest", can0::PORT, 47, {}};
  gyro.SetSimOrientation(170_deg, 3_deg, 4_deg);
  ctre::phoenix6::BaseStatusSignal::WaitForAll(100_ms, devices::registry::MakePhoenixSignalList());
  devices::registry::UpdateAllReports();
  const auto pitch = gyro.GetPitch();
  const auto roll = gyro.GetRoll();
  gyro.IterateSim(30_deg);
  ctre::phoenix6::BaseStatusSignal::WaitForAll(100_ms, devices::registry::MakePhoenixSignalList());
  devices::registry::UpdateAllReports();
  CHECK_THAT(gyro.GetYaw().value(), WithinAbs(200.0, 0.01));
  CHECK(gyro.GetPitch() == pitch);
  CHECK(gyro.GetRoll() == roll);
}

TEST_CASE_METHOD(
  SimDrivebaseTest, "Replay restores the live simulation startup estimate", "[SimDrivebase]") {
  const auto filePath =
    (std::filesystem::temp_directory_path() / "SimDrivebaseStartupPose.wpilog").string();
  auto& poseHandler = PoseHandler::GetInstance();
  wpi::math::Pose2d livePose;
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    constexpr auto PATH = "Drivebase/initialEstimatedPose";
    using wpi::telemetry::TelemetryRegistry;
    auto previousBackend = TelemetryRegistry::GetBackend(PATH);
    TelemetryRegistry::RegisterBackend(
      PATH, std::make_shared<wpi::backend::DataLogTelemetryBackend>(
              log, logging::backends::TELEMETRY_ROOT));
    wpi::log::IntegerLogEntry{log, logging::backends::LOOP_TIMESTAMP_PATH}.Append(20000);
    _drivebase.emplace();
    livePose = poseHandler.GetPose();
    TelemetryRegistry::RegisterBackend(PATH, previousBackend);
    log.Flush();
  }

  REQUIRE(livePose.X() == icGeometry::FIELD_LENGTH / 2);
  poseHandler.SetPose({}, _drivebase->GetSwervePositions());
  _drivebase.reset();
  _arena.Shutdown();

  replay::Start(filePath);
  struct StopReplay {
    ~StopReplay() { replay::Stop(); }
  } stopReplay;
  replay::ReadNextLoop();
  SubDrivebase replayedDrivebase;
  CHECK(poseHandler.GetPose() == livePose);
  CHECK_FALSE(simulation::SimArena::HasActive());
}
