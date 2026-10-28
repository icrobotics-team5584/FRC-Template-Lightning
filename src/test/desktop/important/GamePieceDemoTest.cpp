#include <frc/smartdashboard/SmartDashboard.h>

#include <box2d/box2d.h>
#include <cmath>
#include <limits>

#include "ArenaTest.h"
#include "Robot.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

class GamePieceDemoTest : public ArenaTest {
 protected:
  GamePieceDemoTest() {
    // HAL time resets between tests. Remove old dashboard samples so their later
    // timestamps cannot hide values published by the next simulated robot.
    frc::SmartDashboard::GetEntry("Physics Demo/Spin friction scale").Unpublish();
    for (const auto key : {"Physics Demo/Speed (mps)", "Physics Demo/Lateral drift (cm)",
           "Physics Demo/Travel direction (deg)", "Physics Demo/Travel direction valid",
           "Physics Demo/Contact offset ratio", "Physics Demo/Position Y (m)",
           "Physics Demo/Velocity Y (mps)", "Physics Demo/Launch", "Physics Demo/Friction",
           "Physics Demo/Launch speed (mps)", "Physics Demo/Position X (m)",
           "Physics Demo/Velocity X (mps)", "Physics Demo/Distance from start (m)",
           "Physics Demo/Status", "Physics Demo/Rolling resistance", "Physics Demo/Start rolling",
           "Physics Demo/Motion", "Physics Demo/Rolling spin Y (radps)",
           "Physics Demo/Slip speed (mps)", "Physics Demo/Yaw speed (radps)",
           "Physics Demo/Yaw velocity (radps)"}) {
      frc::SmartDashboard::GetEntry(key).Unpublish();
    }
  }

  // Runs the same callbacks as desktop robot simulation, using the paused test clock.
  void RunRobotTick(Robot& robot) {
    _session.Step([&] {
      robot.RobotPeriodic();
      robot.SimulationPeriodic();
    });
  }
};

TEST_F(GamePieceDemoTest, NormalRobotSimulationLaunchesAndDisplaysLivePhysics) {
  Robot robot;
  robot.SimulationInit();
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  RunRobotTick(robot);
  EXPECT_FALSE(frc::SmartDashboard::GetBoolean("Physics Demo/Launch", true));
  EXPECT_GT(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  EXPECT_LT(frc::SmartDashboard::GetNumber("Physics Demo/Velocity X (mps)", -1.0), 4.0);
  for (int i = 1; i < 50; ++i) {
    RunRobotTick(robot);
  }
  EXPECT_NEAR(
    frc::SmartDashboard::GetNumber("Physics Demo/Distance from start (m)", -1.0), 3.7548, 0.01);
  EXPECT_NEAR(frc::SmartDashboard::GetNumber("Physics Demo/Velocity X (mps)", -1.0), 3.5097, 0.001);
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Motion", ""), "Rolling");
  EXPECT_NEAR(frc::SmartDashboard::GetNumber("Physics Demo/Slip speed (mps)", -1.0), 0.0, 0.001);
  EXPECT_EQ(_arena.GetCurrentTick(), 50u);
}

TEST_F(GamePieceDemoTest, DashboardSettingsRelaunchWithoutAccumulatingBodies) {
  {
    Robot robot;
    robot.SimulationInit();
    for (int attempt = 0; attempt < 2; ++attempt) {
      frc::SmartDashboard::PutNumber("Physics Demo/Friction", 0.0);
      frc::SmartDashboard::PutNumber("Physics Demo/Rolling resistance", 0.0);
      frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", 4.0);
      frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
      for (int i = 0; i < 50; ++i) {
        RunRobotTick(robot);
      }
      EXPECT_NEAR(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 5.0, 0.001);
      EXPECT_NEAR(
        frc::SmartDashboard::GetNumber("Physics Demo/Velocity X (mps)", -1.0), 4.0, 0.001);
      EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
    }
  }
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 0);
}

TEST_F(GamePieceDemoTest, NoSpinLaunchShowsSlidingThenRollingInNormalRobotSimulation) {
  Robot robot;
  robot.SimulationInit();
  frc::SmartDashboard::PutBoolean("Physics Demo/Start rolling", false);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  RunRobotTick(robot);
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Motion", ""), "Sliding");
  for (int i = 1; i < 20; ++i) {
    RunRobotTick(robot);
  }
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Motion", ""), "Rolling");
  EXPECT_GT(frc::SmartDashboard::GetNumber("Physics Demo/Rolling spin Y (radps)", -1.0), 0.0);
  EXPECT_NEAR(frc::SmartDashboard::GetNumber("Physics Demo/Slip speed (mps)", -1.0), 0.0, 0.001);
}

TEST_F(GamePieceDemoTest, DashboardYawLaunchSpinsDownUsingObjectFriction) {
  Robot robot;
  robot.SimulationInit();
  frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", 0.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Yaw speed (radps)", 4.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Friction", 0.1);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  RunRobotTick(robot);
  const double yaw = frc::SmartDashboard::GetNumber("Physics Demo/Yaw velocity (radps)", -1.0);
  EXPECT_GT(yaw, 0.0);
  EXPECT_LT(yaw, 4.0);
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Motion", ""), "Spinning");
  for (int tick = 1; tick < 400; ++tick) {
    RunRobotTick(robot);
  }
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Yaw velocity (radps)", -1.0), 0.0);
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Motion", ""), "Stopped");
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
}

TEST_F(GamePieceDemoTest, NativeDashboardLaunchDisplaysCarpetCurveAndRejectsBadContactSize) {
  Robot robot;
  robot.SimulationInit();
  frc::SmartDashboard::PutNumber("Physics Demo/Contact offset ratio", 0.501);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  RunRobotTick(robot);
  EXPECT_NE(frc::SmartDashboard::GetString("Physics Demo/Status", ""), "Launched");
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Contact offset ratio", 0.2);
  frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", 0.5);
  frc::SmartDashboard::PutNumber("Physics Demo/Yaw speed (radps)", 20.0);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  for (int tick = 0; tick < 50; ++tick) {
    RunRobotTick(robot);
  }
  EXPECT_EQ(frc::SmartDashboard::GetString("Physics Demo/Status", ""), "Launched");
  EXPECT_LT(frc::SmartDashboard::GetNumber("Physics Demo/Position Y (m)", 2.0), 2.0);
  EXPECT_LT(frc::SmartDashboard::GetNumber("Physics Demo/Velocity Y (mps)", 0.0), 0.0);
  EXPECT_LT(frc::SmartDashboard::GetNumber("Physics Demo/Lateral drift (cm)", 0.0), 0.0);
  EXPECT_LT(frc::SmartDashboard::GetNumber("Physics Demo/Travel direction (deg)", 0.0), 0.0);
  EXPECT_TRUE(frc::SmartDashboard::GetBoolean("Physics Demo/Travel direction valid", false));
  frc::SmartDashboard::UpdateValues();
  const auto indicator =
    frc::SmartDashboard::GetEntry("Physics Demo/Field/Spin indicator").GetDoubleArray({});
  ASSERT_EQ(indicator.size(), 6u);
  EXPECT_NEAR(std::hypot(indicator[3] - indicator[0], indicator[4] - indicator[1]), 0.2, 1e-6);
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
}

TEST_F(GamePieceDemoTest, FieldShowsSphereOutlineAndPreservesTrailUntilRelaunch) {
  Robot robot;
  robot.SimulationInit();
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  for (int tick = 0; tick < 50; ++tick) {
    RunRobotTick(robot);
  }
  frc::SmartDashboard::UpdateValues();
  const auto marker =
    frc::SmartDashboard::GetEntry("Physics Demo/Field/Game Piece").GetDoubleArray({});
  ASSERT_GE(marker.size(), 12u);
  const double x = frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0);
  const double y = frc::SmartDashboard::GetNumber("Physics Demo/Position Y (m)", -1.0);
  for (size_t point = 0; point < marker.size(); point += 3) {
    EXPECT_NEAR(std::hypot(marker[point] - x, marker[point + 1] - y), 0.2, 1e-6);
  }
  for (int tick = 0; tick < 450; ++tick) {
    RunRobotTick(robot);
  }
  frc::SmartDashboard::UpdateValues();
  const auto trailEntry = frc::SmartDashboard::GetEntry("Physics Demo/Field/Path");
  const auto stoppedTrail = trailEntry.GetDoubleArray({});
  ASSERT_GT(stoppedTrail.size(), 3u);
  EXPECT_LE(stoppedTrail.size(), 500u * 3u);
  for (int tick = 0; tick < 550; ++tick) {
    RunRobotTick(robot);
  }
  frc::SmartDashboard::UpdateValues();
  EXPECT_EQ(trailEntry.GetDoubleArray({}), stoppedTrail);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  RunRobotTick(robot);
  frc::SmartDashboard::UpdateValues();
  EXPECT_EQ(trailEntry.GetDoubleArray({}).size(), 3u);
}

TEST_F(GamePieceDemoTest, BadLaunchInputsPreservePieceAndArenaResetRecovers) {
  Robot robot;
  robot.SimulationInit();
  for (double bad : {-1.0, std::numeric_limits<double>::quiet_NaN()}) {
    frc::SmartDashboard::PutNumber("Physics Demo/Friction", bad);
    frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
    EXPECT_NO_THROW(RunRobotTick(robot));
    EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
    EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
    EXPECT_NE(frc::SmartDashboard::GetString("Physics Demo/Status", ""), "Launched");
  }
  frc::SmartDashboard::PutNumber("Physics Demo/Friction", 0.5);
  frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", 401.0);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  EXPECT_NO_THROW(RunRobotTick(robot));
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Launch speed (mps)", 4.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Rolling resistance", -0.05);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  EXPECT_NO_THROW(RunRobotTick(robot));
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  frc::SmartDashboard::PutNumber("Physics Demo/Rolling resistance", 0.05);
  frc::SmartDashboard::PutNumber("Physics Demo/Yaw speed (radps)", 1001.0);
  frc::SmartDashboard::PutBoolean("Physics Demo/Launch", true);
  EXPECT_NO_THROW(RunRobotTick(robot));
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
  _arena.Reset();
  EXPECT_NO_THROW(RunRobotTick(robot));
  EXPECT_EQ(b2World_GetCounters(detail::ArenaAccess::GetWorld(_arena)).bodyCount, 1);
  EXPECT_DOUBLE_EQ(frc::SmartDashboard::GetNumber("Physics Demo/Position X (m)", -1.0), 1.0);
}

}  // namespace
}  // namespace simulation
