#include <frc/Encoder.h>
#include <frc/RobotController.h>
#include <frc/RobotState.h>
#include <frc/Timer.h>
#include <frc/simulation/EncoderSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>

#include <box2d/box2d.h>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "ArenaTest.h"
#include "Robot.h"
#include "simulation/detail/ArenaAccess.h"

namespace simulation {
namespace {

using detail::ArenaAccess;

b2BodyId AddBox(b2WorldId world, float x, b2BodyType type = b2_dynamicBody) {
  auto bodyDefinition = b2DefaultBodyDef();
  bodyDefinition.type = type;
  bodyDefinition.position = {x, 0.0f};
  auto body = b2CreateBody(world, &bodyDefinition);
  auto shapeDefinition = b2DefaultShapeDef();
  shapeDefinition.enableContactEvents = true;
  auto box = b2MakeBox(0.5f, 0.5f);
  b2CreatePolygonShape(body, &shapeDefinition, &box);
  return body;
}

class ProbeSubsystem : public frc2::SubsystemBase {
 public:
  void Periodic() override {
    ++periodicCalls;
    SimArena::GetInstance().RecordEvent("periodic");
  }
  void SimulationPeriodic() override {
    observedOutput = output;
    SimArena::GetInstance().RecordEvent("simulation");
  }
  int periodicCalls = 0;
  int output = 0;
  int observedOutput = -1;
};

// A test drivebase that connects a world body to an encoder.
// Used to check when the scheduler, physics, and sensor updates happen.
class DrivebaseProbe : public frc2::SubsystemBase {
 public:
  explicit DrivebaseProbe(b2BodyId body) : _body(body) {
    _encoder.SetDistancePerPulse(0.0001);
    // A reused encoder channel can retain data from an earlier test.
    _encoderSim.SetDistance(0.0);
  }
  void SimulationPeriodic() override {
    ++simulationCalls;
    _encoderSim.SetDistance(b2Body_GetPosition(_body).x);
    b2Body_SetLinearVelocity(_body, {requestedSpeed, 0.0f});
  }
  double GetDistance() const { return _encoder.GetDistance(); }
  float requestedSpeed = 0.0f;
  int simulationCalls = 0;

 private:
  b2BodyId _body;
  frc::Encoder _encoder{0, 1};
  frc::sim::EncoderSim _encoderSim{_encoder};
};

TEST(SimArenaLifecycleTest, GetInstanceCreatesAndReusesArenaAfterShutdown) {
  SimulationTestSession session;
  ASSERT_FALSE(SimArena::HasActive());
  auto& first = SimArena::GetInstance();
  const auto world = ArenaAccess::GetWorld(first);
  EXPECT_EQ(&first, &SimArena::GetInstance());
  first.Shutdown();
  EXPECT_FALSE(b2World_IsValid(world));
  auto& next = SimArena::GetInstance();
  EXPECT_TRUE(b2World_IsValid(ArenaAccess::GetWorld(next)));
  next.Shutdown();
}

TEST_F(ArenaTest, ConstructsEmptyPlanarWorldAndRejectsSecondArena) {
  EXPECT_EQ(&SimArena::GetInstance(), &_arena);
  EXPECT_TRUE(frc::sim::IsTimingPaused());
  EXPECT_EQ(_arena.GetCurrentTick(), 0u);
  EXPECT_EQ(frc::Timer::GetFPGATimestamp(), units::second_t{0});
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
  EXPECT_TRUE(_arena.GetEvents().empty());
  const auto world = ArenaAccess::GetWorld(_arena);
  ASSERT_TRUE(b2World_IsValid(world));
  EXPECT_EQ(b2World_GetCounters(world).bodyCount, 0);
  EXPECT_EQ(b2World_GetGravity(world).x, 0.0f);
  EXPECT_EQ(b2World_GetGravity(world).y, 0.0f);
  EXPECT_THROW(SimArena other, std::logic_error);
  EXPECT_EQ(&SimArena::GetInstance(), &_arena);
}

TEST_F(ArenaTest, HarnessAdvancesHALAndPhysicsInTwentyMillisecondTicks) {
  auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
  StepTicks(0);
  EXPECT_EQ(_arena.GetCurrentTick(), 0u);
  StepTicks(50);
  EXPECT_EQ(_arena.GetCurrentTick(), 50u);
  EXPECT_EQ(frc::Timer::GetFPGATimestamp(), units::second_t{1});
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 1000000u);
  EXPECT_NEAR(b2Body_GetPosition(body).x, 1.0f, 1e-5f);
  EXPECT_GE(_arena.GetLastTickWallTime(), units::second_t{0});
}

TEST_F(ArenaTest, UsesFivePhysicsSubstepsPerRobotTick) {
  auto definition = b2DefaultWorldDef();
  definition.gravity = {0.0f, 0.0f};
  const auto reference = b2CreateWorld(&definition);
  const auto coarse = b2CreateWorld(&definition);
  const auto actualBody = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  const auto referenceBody = AddBox(reference, 0.0f);
  const auto coarseBody = AddBox(coarse, 0.0f);
  b2Body_ApplyForceToCenter(actualBody, {100.0f, 0.0f}, true);
  b2Body_ApplyForceToCenter(referenceBody, {100.0f, 0.0f}, true);
  b2Body_ApplyForceToCenter(coarseBody, {100.0f, 0.0f}, true);
  _arena.Step();
  b2World_Step(reference, 0.020f, 5);
  b2World_Step(coarse, 0.020f, 1);
  EXPECT_FLOAT_EQ(b2Body_GetPosition(actualBody).x, b2Body_GetPosition(referenceBody).x);
  EXPECT_FLOAT_EQ(
    b2Body_GetLinearVelocity(actualBody).x, b2Body_GetLinearVelocity(referenceBody).x);
  EXPECT_GT(std::abs(b2Body_GetPosition(actualBody).x - b2Body_GetPosition(coarseBody).x), 0.001f);
  b2DestroyWorld(reference);
  b2DestroyWorld(coarse);
}

TEST_F(ArenaTest, ArenaStepDoesNotAdvanceHALRunCommandsOrWriteSensors) {
  const auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  DrivebaseProbe subsystem{body};
  int executions = 0;
  auto command = frc2::cmd::Run([&] { ++executions; }, {&subsystem});
  command.Schedule();
  b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
  const auto halTime = frc::RobotController::GetFPGATime();
  _arena.Step();
  EXPECT_EQ(frc::RobotController::GetFPGATime(), halTime);
  EXPECT_EQ(executions, 0);
  EXPECT_EQ(subsystem.simulationCalls, 0);
  EXPECT_DOUBLE_EQ(subsystem.GetDistance(), 0.0);
  EXPECT_NEAR(b2Body_GetPosition(body).x, 0.020f, 1e-6f);
  command.Cancel();
}

TEST_F(ArenaTest, SubsystemOwnsSensorFeedbackAndConsumesPreviousArenaState) {
  const auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  DrivebaseProbe subsystem{body};
  auto command = frc2::cmd::Run([&] { subsystem.requestedSpeed = 1.0f; }, {&subsystem});
  command.Schedule();
  Step();  // Subsystem runs before Execute, so it still applies zero speed.
  EXPECT_EQ(subsystem.simulationCalls, 1);
  EXPECT_FLOAT_EQ(b2Body_GetPosition(body).x, 0.0f);
  Step();  // Subsystem applies speed, then the arena moves the body.
  EXPECT_NEAR(b2Body_GetPosition(body).x, 0.020f, 1e-6f);
  EXPECT_DOUBLE_EQ(subsystem.GetDistance(), 0.0);
  Step();  // The subsystem copies the previous world position into its encoder.
  EXPECT_NEAR(subsystem.GetDistance(), 0.020, 0.0001);
  EXPECT_NEAR(b2Body_GetPosition(body).x, 0.040f, 1e-6f);
  EXPECT_EQ(subsystem.simulationCalls, 3);
  command.Cancel();
}

TEST_F(ArenaTest, ArenaResetOnlyReplacesWorldAndEvents) {
  ProbeSubsystem subsystem;
  auto command = frc2::cmd::Run([] {}, {&subsystem});
  command.Schedule();
  const auto oldWorld = ArenaAccess::GetWorld(_arena);
  const auto oldBody = AddBox(oldWorld, 0.0f);
  int polls = 0;
  frc2::CommandScheduler::GetInstance().GetDefaultButtonLoop()->Bind([&] { ++polls; });
  StepTicks(3);
  _arena.Reset();
  EXPECT_TRUE(command.IsScheduled());
  EXPECT_TRUE(frc::RobotState::IsEnabled());
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 60000u);
  EXPECT_FALSE(b2World_IsValid(oldWorld));
  EXPECT_FALSE(b2Body_IsValid(oldBody));
  EXPECT_EQ(b2World_GetCounters(ArenaAccess::GetWorld(_arena)).bodyCount, 0);
  EXPECT_EQ(_arena.GetCurrentTick(), 0u);
  EXPECT_TRUE(_arena.GetEvents().empty());
  Step();
  EXPECT_EQ(subsystem.periodicCalls, 4);
  EXPECT_EQ(polls, 4);
  EXPECT_EQ(_arena.GetEvents().front().sequence, 0u);
  _session.Reset();
}

TEST_F(ArenaTest, HarnessResetRemovesWorldCommandsBindingsRegistrationsAndTime) {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto command = frc2::cmd::RunEnd([] {}, [&] { interrupted = true; }, {&subsystem});
  command.Schedule();
  const auto oldBody = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  int polls = 0;
  frc2::CommandScheduler::GetInstance().GetDefaultButtonLoop()->Bind([&] { ++polls; });
  StepTicks(3);
  ResetSimulation();
  EXPECT_TRUE(interrupted);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_FALSE(b2Body_IsValid(oldBody));
  EXPECT_EQ(_arena.GetCurrentTick(), 0u);
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
  EXPECT_TRUE(_arena.GetEvents().empty());
  EXPECT_TRUE(frc::RobotState::IsDisabled());
  Step();
  EXPECT_EQ(polls, 3);
  EXPECT_EQ(subsystem.periodicCalls, 3);
}

TEST_F(ArenaTest, HarnessCancelsDefaultCommandsAndPreventsReschedulingFromEnd) {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto replacement = frc2::cmd::Run([] {});
  subsystem.SetDefaultCommand(frc2::cmd::RunEnd([] {},
    [&] {
      interrupted = true;
      replacement.Schedule();
    },
    {&subsystem}));
  Step();
  EXPECT_TRUE(subsystem.GetDefaultCommand()->IsScheduled());
  ResetSimulation();
  EXPECT_TRUE(interrupted);
  EXPECT_FALSE(replacement.IsScheduled());
  EXPECT_EQ(subsystem.GetDefaultCommand(), nullptr);
  Step();
  EXPECT_EQ(subsystem.periodicCalls, 1);
}

TEST_F(ArenaTest, CommandTimeoutsUseHarnessTime) {
  auto command = frc2::cmd::Wait(units::second_t{0.090});
  command.Schedule();
  StepTicks(4);
  EXPECT_TRUE(command.IsScheduled());
  Step();
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 100000u);
}

TEST_F(ArenaTest, HarnessRequiresResetAfterRecursiveOrFailedTick) {
  EXPECT_THROW(_session.Step([&] { Step(); }), std::logic_error);
  EXPECT_THROW(Step(), std::logic_error);
  ResetSimulation();
  EXPECT_THROW(_session.Step([&] { _session.Reset(); }), std::logic_error);
  ResetSimulation();
  EXPECT_THROW(
    _session.Step([] { throw std::runtime_error("subsystem failure"); }), std::runtime_error);
  EXPECT_THROW(Step(), std::logic_error);
  ResetSimulation();
  EXPECT_NO_THROW(Step());
}

TEST_F(ArenaTest, OwnsEventTextAndUsesHALTimestampIndependentlyOfStepCount) {
  std::string name = "created";
  _arena.RecordEvent(name);
  name = "changed";
  frc::sim::StepTimingAsync(units::second_t{0.125});
  _arena.Step();
  _arena.RecordEvent("physics-complete");
  EXPECT_EQ(_arena.GetEvents()[0].name, "created");
  EXPECT_EQ(_arena.GetEvents()[0].time, units::second_t{0});
  EXPECT_EQ(_arena.GetEvents()[1].sequence, 1u);
  EXPECT_EQ(_arena.GetEvents()[1].tick, 1u);
  EXPECT_EQ(_arena.GetEvents()[1].time, units::second_t{0.125});
  _arena.Reset();
  EXPECT_EQ(_arena.GetCurrentTick(), 0u);
  EXPECT_EQ(frc::Timer::GetFPGATimestamp(), units::second_t{0.125});
  EXPECT_THROW(_arena.RecordEvent(""), std::invalid_argument);
}

TEST_F(ArenaTest, ArenaAllowsRunningHALClockButHarnessRequiresPausedClock) {
  frc::sim::ResumeTiming();
  EXPECT_NO_THROW(_arena.Step());
  EXPECT_FALSE(frc::sim::IsTimingPaused());
  EXPECT_THROW(Step(), std::logic_error);
  ResetSimulation();
  EXPECT_NO_THROW(Step());
}

TEST(SimArenaLifecycleTest, ArenaLifecyclePreservesSchedulerDriverStationAndClock) {
  SimulationTestSession session;
  frc::sim::StepTiming(units::second_t{0.5});
  frc::sim::DriverStationSim::SetDsAttached(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  int executions = 0;
  int polls = 0;
  class EmptySubsystem : public frc2::SubsystemBase {};
  EmptySubsystem subsystem;
  auto command = frc2::cmd::Run([&] { ++executions; }, {&subsystem});
  command.Schedule();
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  scheduler.GetDefaultButtonLoop()->Bind([&] { ++polls; });
  b2WorldId world{};
  b2BodyId body{};
  {
    SimArena arena;
    world = ArenaAccess::GetWorld(arena);
    body = AddBox(world, 0.0f);
    arena.Step();
  }
  EXPECT_FALSE(b2World_IsValid(world));
  EXPECT_FALSE(b2Body_IsValid(body));
  EXPECT_FALSE(SimArena::HasActive());
  EXPECT_TRUE(command.IsScheduled());
  EXPECT_TRUE(frc::RobotState::IsEnabled());
  EXPECT_TRUE(frc::sim::IsTimingPaused());
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 500000u);
  EXPECT_EQ(executions, 0);
  scheduler.Run();
  EXPECT_EQ(executions, 1);
  EXPECT_EQ(polls, 1);
  session.Shutdown();
}

TEST(SimArenaLifecycleTest, HarnessTeardownRestoresTimingModeAndCancelsCommands) {
  for (bool paused : {false, true}) {
    if (paused) {
      frc::sim::PauseTiming();
    } else {
      frc::sim::ResumeTiming();
    }
    bool interrupted = false;
    auto command = frc2::cmd::RunEnd([] {}, [&] { interrupted = true; });
    {
      SimulationTestSession session;
      frc::sim::DriverStationSim::SetDsAttached(true);
      frc::sim::DriverStationSim::SetEnabled(true);
      frc::sim::DriverStationSim::NotifyNewData();
      command.Schedule();
      EXPECT_THROW(SimulationTestSession other, std::logic_error);
    }
    EXPECT_TRUE(interrupted);
    EXPECT_FALSE(command.IsScheduled());
    EXPECT_EQ(frc::sim::IsTimingPaused(), paused);
    if (paused) {
      EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
    }
  }
  frc::sim::ResumeTiming();
}

TEST_F(ArenaTest, ShutdownIsIdempotentAndOldArenaCannotDisturbNewSession) {
  _arena.Shutdown();
  EXPECT_FALSE(SimArena::HasActive());
  EXPECT_THROW(_arena.Step(), std::logic_error);
  EXPECT_THROW(_arena.Reset(), std::logic_error);
  SimArena next;
  _arena.Shutdown();
  EXPECT_EQ(&SimArena::GetInstance(), &next);
  EXPECT_NO_THROW(next.Step());
}

class OwnedSubsystemTest : public ArenaTest {
 protected:
  ~OwnedSubsystemTest() override {
    EXPECT_TRUE(_interrupted);
    EXPECT_EQ(&SimArena::GetInstance(), &_arena);
    EXPECT_FALSE(_command->IsScheduled());
    EXPECT_TRUE(b2Body_IsValid(_body));
    b2DestroyBody(_body);
  }
  ProbeSubsystem _subsystem;
  b2BodyId _body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  bool _interrupted = false;
  std::optional<frc2::CommandPtr> _command;
};

TEST_F(OwnedSubsystemTest, FixtureCancelsBeforeDerivedMembersAreDestroyed) {
  _command.emplace(frc2::cmd::RunEnd([] {},
    [&] {
      EXPECT_EQ(&SimArena::GetInstance(), &_arena);
      _subsystem.output = 0;
      _interrupted = true;
    },
    {&_subsystem}));
  _command->Schedule();
  Step();
  ASSERT_TRUE(_command->IsScheduled());
}

TEST(RobotSimulationTest, SimulationPeriodicStepsArenaAfterRobotPeriodicScheduler) {
  SimulationTestSession session;
  SimArena arena;
  frc::sim::DriverStationSim::SetDsAttached(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  {
    Robot robot;
    robot.SimulationInit();
    // Normal robot startup must not populate the arena with demo bodies.
    EXPECT_EQ(b2World_GetCounters(ArenaAccess::GetWorld(arena)).bodyCount, 0);
    ProbeSubsystem subsystem;
    const auto body = AddBox(ArenaAccess::GetWorld(arena), 0.0f);
    int executions = 0;
    auto command = frc2::cmd::Run(
      [&] {
        ++executions;
        EXPECT_EQ(arena.GetCurrentTick(), static_cast<std::uint64_t>(executions - 1));
        EXPECT_EQ(subsystem.periodicCalls, executions);
        arena.RecordEvent("command");
        b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
      },
      {&subsystem});
    command.Schedule();
    for (int tick = 1; tick <= 3; ++tick) {
      session.Step([&] {
        robot.RobotPeriodic();
        EXPECT_EQ(arena.GetCurrentTick(), static_cast<std::uint64_t>(tick - 1));
        robot.SimulationPeriodic();
      });
      EXPECT_EQ(arena.GetCurrentTick(), static_cast<std::uint64_t>(tick));
      EXPECT_EQ(executions, tick);
      EXPECT_EQ(subsystem.periodicCalls, tick);
      EXPECT_EQ(frc::RobotController::GetFPGATime(), tick * 20000u);
      EXPECT_NEAR(b2Body_GetPosition(body).x, tick * 0.020f, 1e-6f);
    }
    const std::vector<std::string> expected{"periodic", "simulation", "command"};
    ASSERT_EQ(arena.GetEvents().size(), 9u);
    for (std::size_t index = 0; index < arena.GetEvents().size(); ++index) {
      EXPECT_EQ(arena.GetEvents()[index].name, expected[index % 3]);
      EXPECT_EQ(arena.GetEvents()[index].tick, index / 3);
    }
    command.Cancel();
    frc::sim::ResumeTiming();
    robot.RobotPeriodic();
    EXPECT_EQ(arena.GetCurrentTick(), 3u);
    robot.SimulationPeriodic();
    EXPECT_FALSE(frc::sim::IsTimingPaused());
    EXPECT_EQ(arena.GetCurrentTick(), 4u);
    session.Shutdown();
  }
  EXPECT_EQ(&SimArena::GetInstance(), &arena);
}

struct ScenarioResult {
  std::vector<SimEvent> events;
  b2Vec2 position;
  b2Vec2 velocity;
};

ScenarioResult RunScenario(float speed) {
  SimulationTestSession session;
  SimArena arena;
  ProbeSubsystem subsystem;
  const auto world = ArenaAccess::GetWorld(arena);
  AddBox(world, 3.0f, b2_staticBody);
  const auto moving = AddBox(world, 0.0f);
  b2Body_SetLinearVelocity(moving, {speed, 0.0f});
  for (int tick = 0; tick < 750; ++tick) {
    session.Step(arena);
    const auto contacts = b2World_GetContactEvents(world);
    for (int i = 0; i < contacts.beginCount; ++i) {
      arena.RecordEvent("contact-begin");
    }
    for (int i = 0; i < contacts.endCount; ++i) {
      arena.RecordEvent("contact-end");
    }
  }
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 15000000u);
  ScenarioResult result{{arena.GetEvents().begin(), arena.GetEvents().end()},
    b2Body_GetPosition(moving), b2Body_GetLinearVelocity(moving)};
  session.Shutdown();
  return result;
}

void ExpectEquivalent(const ScenarioResult& first, const ScenarioResult& second) {
  EXPECT_EQ(first.events, second.events);
  EXPECT_NEAR(first.position.x, second.position.x, 1e-6f);
  EXPECT_NEAR(first.position.y, second.position.y, 1e-6f);
  EXPECT_NEAR(first.velocity.x, second.velocity.x, 1e-6f);
  EXPECT_NEAR(first.velocity.y, second.velocity.y, 1e-6f);
}

TEST(SimArenaDeterminismTest, RepeatedAndReversedScenariosHaveEquivalentStateAndEventOrder) {
  const auto started = std::chrono::steady_clock::now();
  const auto firstA = RunScenario(1.0f);
  const double elapsed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  RecordProperty("fifteen_second_scenario_wall_seconds", std::to_string(elapsed));
  const auto firstB = RunScenario(2.0f);
  const auto reversedB = RunScenario(2.0f);
  const auto reversedA = RunScenario(1.0f);
  ExpectEquivalent(firstA, reversedA);
  ExpectEquivalent(firstB, reversedB);
  EXPECT_NE(firstA.events, firstB.events);
  EXPECT_NEAR(firstA.position.x, 2.0f, 0.02f);
  EXPECT_NEAR(firstA.velocity.x, 0.0f, 1e-5f);
  bool sawContact = false;
  for (const auto& event : firstA.events) {
    sawContact |= event.name == "contact-begin";
  }
  EXPECT_TRUE(sawContact);
}

}  // namespace
}  // namespace simulation
