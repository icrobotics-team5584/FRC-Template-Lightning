#include <frc/RobotController.h>
#include <frc/RobotState.h>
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

#include "SimTest.h"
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
    SimArena::Active().RecordEvent("periodic");
  }
  void SimulationPeriodic() override {
    observedOutput = output;
    SimArena::Active().RecordEvent("simulation");
  }
  int periodicCalls = 0;
  int output = 0;
  int observedOutput = -1;
};

TEST(SimArenaLifecycleTest, MissingActiveArenaHasActionableDiagnostic) {
  ASSERT_FALSE(SimArena::HasActive());
  try {
    SimArena::Active();
    FAIL() << "Missing arena must fail";
  } catch (const std::logic_error& error) {
    EXPECT_NE(std::string{error.what()}.find("no active arena"), std::string::npos);
    EXPECT_NE(std::string{error.what()}.find("SimulationPeriodic"), std::string::npos);
  }
}

TEST_F(SimTest, ConstructsEmptyPlanarWorldAndRejectsSecondSession) {
  EXPECT_EQ(&SimArena::Active(), &arena);
  EXPECT_TRUE(frc::sim::IsTimingPaused());
  EXPECT_EQ(arena.Tick(), 0u);
  EXPECT_EQ(arena.Time(), units::second_t{0});
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
  EXPECT_TRUE(arena.Events().empty());
  const auto world = ArenaAccess::World(arena);
  ASSERT_TRUE(b2World_IsValid(world));
  EXPECT_EQ(b2World_GetCounters(world).bodyCount, 0);
  EXPECT_EQ(b2World_GetGravity(world).x, 0.0f);
  EXPECT_EQ(b2World_GetGravity(world).y, 0.0f);
  EXPECT_THROW(SimArena other, std::logic_error);
  EXPECT_EQ(&SimArena::Active(), &arena);
}

TEST_F(SimTest, AdvancesHALAndPhysicsInTwentyMillisecondTicks) {
  auto body = AddBox(ArenaAccess::World(arena), 0.0f);
  b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
  arena.StepTicks(0);
  EXPECT_EQ(arena.Tick(), 0u);
  arena.StepTicks(50);
  EXPECT_EQ(arena.Tick(), 50u);
  EXPECT_EQ(arena.Time(), units::second_t{1});
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 1000000u);
  EXPECT_NEAR(b2Body_GetPosition(body).x, 1.0f, 1e-5f);
  EXPECT_GE(arena.LastTickWallTime(), units::second_t{0});
}

TEST_F(SimTest, UsesFivePhysicsSubstepsPerRobotTick) {
  auto definition = b2DefaultWorldDef();
  definition.gravity = {0.0f, 0.0f};
  const auto reference = b2CreateWorld(&definition);
  const auto coarse = b2CreateWorld(&definition);
  const auto actualBody = AddBox(ArenaAccess::World(arena), 0.0f);
  const auto referenceBody = AddBox(reference, 0.0f);
  const auto coarseBody = AddBox(coarse, 0.0f);
  b2Body_ApplyForceToCenter(actualBody, {100.0f, 0.0f}, true);
  b2Body_ApplyForceToCenter(referenceBody, {100.0f, 0.0f}, true);
  b2Body_ApplyForceToCenter(coarseBody, {100.0f, 0.0f}, true);
  arena.Step();
  b2World_Step(reference, 0.020f, 5);
  b2World_Step(coarse, 0.020f, 1);
  EXPECT_FLOAT_EQ(b2Body_GetPosition(actualBody).x, b2Body_GetPosition(referenceBody).x);
  EXPECT_FLOAT_EQ(
    b2Body_GetLinearVelocity(actualBody).x, b2Body_GetLinearVelocity(referenceBody).x);
  EXPECT_GT(std::abs(b2Body_GetPosition(actualBody).x - b2Body_GetPosition(coarseBody).x), 0.001f);
  b2DestroyWorld(reference);
  b2DestroyWorld(coarse);
}

TEST_F(SimTest, OrdersSubsystemsCommandsPhysicsSensorsAndLogging) {
  ProbeSubsystem subsystem;
  const auto body = AddBox(ArenaAccess::World(arena), 0.0f);
  auto command = frc2::cmd::Run(
    [&] {
      subsystem.output = 1;
      arena.RecordEvent("command");
    },
    {&subsystem});
  command.Schedule();
  float sensorPosition = -1.0f;
  arena.Step({
    .beforePhysics =
      [&] {
        arena.RecordEvent("before-physics");
        EXPECT_EQ(subsystem.output, 1);
        EXPECT_EQ(b2Body_GetPosition(body).x, 0.0f);
        b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
      },
    .updateSensors =
      [&] {
        sensorPosition = b2Body_GetPosition(body).x;
        arena.RecordEvent("sensors");
      },
    .log =
      [&] {
        EXPECT_NEAR(sensorPosition, 0.020f, 1e-6f);
        arena.RecordEvent("log");
      },
  });
  EXPECT_EQ(subsystem.periodicCalls, 1);
  EXPECT_EQ(subsystem.observedOutput, 0);
  const std::vector<std::string> expected{
    "periodic", "simulation", "command", "before-physics", "sensors", "log"};
  ASSERT_EQ(arena.Events().size(), expected.size());
  for (std::size_t index = 0; index < expected.size(); ++index) {
    const auto& event = arena.Events()[index];
    EXPECT_EQ(event.name, expected[index]);
    EXPECT_EQ(event.sequence, index);
    EXPECT_EQ(event.tick, 1u);
    EXPECT_EQ(event.time, units::second_t{0.020});
  }
  arena.Step();
  EXPECT_EQ(subsystem.observedOutput, 1);
  command.Cancel();
}

TEST_F(SimTest, ResetRemovesWorldCommandsBindingsRegistrationsTimeAndEvents) {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto command = frc2::cmd::RunEnd([] {}, [&] { interrupted = true; }, {&subsystem});
  command.Schedule();
  const auto oldWorld = ArenaAccess::World(arena);
  const auto oldBody = AddBox(oldWorld, 0.0f);
  int polls = 0;
  frc2::CommandScheduler::GetInstance().GetDefaultButtonLoop()->Bind([&] { ++polls; });
  arena.StepTicks(3);
  EXPECT_EQ(polls, 3);
  arena.Reset();
  EXPECT_TRUE(interrupted);
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_FALSE(b2World_IsValid(oldWorld));
  EXPECT_FALSE(b2Body_IsValid(oldBody));
  EXPECT_EQ(b2World_GetCounters(ArenaAccess::World(arena)).bodyCount, 0);
  EXPECT_EQ(arena.Tick(), 0u);
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
  EXPECT_TRUE(arena.Events().empty());
  EXPECT_TRUE(frc::RobotState::IsDisabled());
  arena.Step();
  EXPECT_EQ(polls, 3);
  EXPECT_EQ(subsystem.periodicCalls, 3);
  arena.RecordEvent("fresh");
  EXPECT_EQ(arena.Events().front().sequence, 0u);
}

TEST_F(SimTest, ResetCancelsDefaultCommandAndPreventsSchedulingFromItsEndCallback) {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto replacement = frc2::cmd::Run([] {});
  subsystem.SetDefaultCommand(frc2::cmd::RunEnd([] {},
    [&] {
      interrupted = true;
      replacement.Schedule();
    },
    {&subsystem}));
  arena.Step();
  EXPECT_TRUE(subsystem.GetDefaultCommand()->IsScheduled());
  arena.Reset();
  EXPECT_TRUE(interrupted);
  EXPECT_FALSE(replacement.IsScheduled());
  EXPECT_EQ(subsystem.GetDefaultCommand(), nullptr);
  arena.Step();
  EXPECT_EQ(subsystem.periodicCalls, 1);
}

TEST_F(SimTest, CommandTimeoutsUseSimulationTime) {
  // Avoid a floating-point equality boundary in WPILib's microsecond-to-second
  // conversion: 90 ms must expire on the fifth 20 ms scheduler tick.
  auto command = frc2::cmd::Wait(units::second_t{0.090});
  command.Schedule();
  arena.StepTicks(4);
  EXPECT_TRUE(command.IsScheduled());
  arena.Step();
  EXPECT_FALSE(command.IsScheduled());
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 100000u);
}

TEST_F(SimTest, RejectsRecursiveSteppingAndRequiresResetAfterCallbackFailure) {
  EXPECT_THROW(arena.Step({.beforePhysics = [&] { arena.Step(); }}), std::logic_error);
  EXPECT_THROW(arena.Step(), std::logic_error);
  arena.Reset();
  EXPECT_THROW(arena.Step({.updateSensors = [&] { arena.Reset(); }}), std::logic_error);
  arena.Reset();
  EXPECT_THROW(
    arena.Step({.log = [] { throw std::runtime_error("sensor failure"); }}), std::runtime_error);
  EXPECT_THROW(arena.Step(), std::logic_error);
  arena.Reset();
  EXPECT_NO_THROW(arena.Step());
}

TEST_F(SimTest, OwnsEventTextAndRejectsEmptyNames) {
  std::string name = "created";
  arena.RecordEvent(name);
  name = "changed";
  EXPECT_EQ(arena.Events()[0].name, "created");
  EXPECT_THROW(arena.RecordEvent(""), std::invalid_argument);
}

TEST_F(SimTest, RejectsWallClockDrivenTiming) {
  frc::sim::ResumeTiming();
  EXPECT_THROW(arena.Step(), std::logic_error);
  arena.Reset();
  EXPECT_NO_THROW(arena.Step());
}

TEST(SimArenaLifecycleTest, TeardownCancelsCommandsAndRestoresTimingMode) {
  for (bool paused : {false, true}) {
    if (paused) {
      frc::sim::PauseTiming();
    } else {
      frc::sim::ResumeTiming();
    }
    bool interrupted = false;
    auto command = frc2::cmd::RunEnd([] {}, [&] { interrupted = true; });
    b2WorldId world{};
    b2BodyId body{};
    {
      SimArena arena;
      frc::sim::DriverStationSim::SetDsAttached(true);
      frc::sim::DriverStationSim::SetEnabled(true);
      frc::sim::DriverStationSim::NotifyNewData();
      world = ArenaAccess::World(arena);
      body = AddBox(world, 0.0f);
      command.Schedule();
      arena.Step();
    }
    EXPECT_TRUE(interrupted);
    EXPECT_FALSE(command.IsScheduled());
    EXPECT_FALSE(b2World_IsValid(world));
    EXPECT_FALSE(b2Body_IsValid(body));
    EXPECT_FALSE(SimArena::HasActive());
    EXPECT_EQ(frc::sim::IsTimingPaused(), paused);
    if (paused) {
      EXPECT_EQ(frc::RobotController::GetFPGATime(), 0u);
    }
  }
  frc::sim::ResumeTiming();
}

TEST_F(SimTest, ShutdownIsIdempotentAndOldArenaCannotDisturbNewSession) {
  arena.Shutdown();
  EXPECT_FALSE(SimArena::HasActive());
  EXPECT_THROW(arena.Step(), std::logic_error);
  EXPECT_THROW(arena.Reset(), std::logic_error);
  SimArena next;
  arena.Shutdown();
  EXPECT_EQ(&SimArena::Active(), &next);
  EXPECT_NO_THROW(next.Step());
}

class OwnedSubsystemTest : public SimTest {
 protected:
  ~OwnedSubsystemTest() override {
    EXPECT_TRUE(interrupted);
    EXPECT_FALSE(SimArena::HasActive());
    EXPECT_FALSE(command->IsScheduled());
  }
  ProbeSubsystem subsystem;
  bool interrupted = false;
  std::optional<frc2::CommandPtr> command;
};

TEST_F(OwnedSubsystemTest, FixtureCancelsBeforeDerivedMembersAreDestroyed) {
  command.emplace(frc2::cmd::RunEnd([] {},
    [&] {
      EXPECT_EQ(&SimArena::Active(), &arena);
      subsystem.output = 0;
      interrupted = true;
    },
    {&subsystem}));
  command->Schedule();
  arena.Step();
  ASSERT_TRUE(command->IsScheduled());
  // Deliberately leave the command scheduled; SimTest::TearDown owns cleanup.
}

struct ScenarioResult {
  std::vector<SimEvent> events;
  b2Vec2 position;
  b2Vec2 velocity;
};

ScenarioResult RunScenario(float speed) {
  SimArena arena;
  ProbeSubsystem subsystem;
  const auto world = ArenaAccess::World(arena);
  AddBox(world, 3.0f, b2_staticBody);
  const auto moving = AddBox(world, 0.0f);
  b2Body_SetLinearVelocity(moving, {speed, 0.0f});
  arena.StepTicks(750, {.updateSensors = [&] {
    const auto contacts = b2World_GetContactEvents(world);
    for (int i = 0; i < contacts.beginCount; ++i) {
      arena.RecordEvent("contact-begin");
    }
    for (int i = 0; i < contacts.endCount; ++i) {
      arena.RecordEvent("contact-end");
    }
  }});
  EXPECT_EQ(frc::RobotController::GetFPGATime(), 15000000u);
  ScenarioResult result{{arena.Events().begin(), arena.Events().end()}, b2Body_GetPosition(moving),
    b2Body_GetLinearVelocity(moving)};
  arena.Shutdown();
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
