#include "utilities/ICGeometry.h"
#include "utilities/PoseHandler.h"

#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/hardware/rotation/Encoder.hpp>
#include <wpi/simulation/EncoderSim.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/system/RobotController.hpp>
#include <wpi/system/Timer.hpp>

#include <box2d/box2d.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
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

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinULP;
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

class ProbeSubsystem : public wpi::cmd::SubsystemBase {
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
class DrivebaseProbe : public wpi::cmd::SubsystemBase {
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
  wpi::Encoder _encoder{0, 1};
  wpi::sim::EncoderSim _encoderSim{_encoder};
};

TEST_CASE("Get instance creates and reuses arena after shutdown", "[SimArena]") {
  SimulationTestSession session;
  REQUIRE_FALSE(SimArena::HasActive());
  auto& first = SimArena::GetInstance();
  const auto world = ArenaAccess::GetWorld(first);
  CHECK(&first == &SimArena::GetInstance());
  first.Shutdown();
  CHECK_FALSE(b2World_IsValid(world));
  auto& next = SimArena::GetInstance();
  CHECK(b2World_IsValid(ArenaAccess::GetWorld(next)));
  next.Shutdown();
}

TEST_CASE_METHOD(
  ArenaTest, "Constructs empty planar world and rejects second arena", "[SimArena]") {
  CHECK(&SimArena::GetInstance() == &_arena);
  CHECK(wpi::sim::IsTimingPaused());
  CHECK(_arena.GetCurrentTick() == 0u);
  CHECK(_session.GetElapsedNanoseconds() == 0);
  CHECK(_arena.GetEvents().empty());
  const auto world = ArenaAccess::GetWorld(_arena);
  REQUIRE(b2World_IsValid(world));
  CHECK(b2World_GetCounters(world).bodyCount == 0);
  CHECK(b2World_GetGravity(world).x == 0.0f);
  CHECK(b2World_GetGravity(world).y == 0.0f);
  CHECK_THROWS_AS(SimArena{}, std::logic_error);
  CHECK(&SimArena::GetInstance() == &_arena);
}

TEST_CASE_METHOD(
  ArenaTest, "Harness advances HAL and physics in twenty millisecond ticks", "[SimArena]") {
  auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
  StepTicks(0);
  CHECK(_arena.GetCurrentTick() == 0u);
  StepTicks(50);
  CHECK(_arena.GetCurrentTick() == 50u);
  CHECK(_session.GetElapsedNanoseconds() == 1'000'000'000);
  CHECK_THAT(b2Body_GetPosition(body).x, WithinAbs(1.0f, 1e-5f));
  CHECK(_arena.GetLastTickWallTime() >= wpi::units::second_t{0});
}

TEST_CASE_METHOD(ArenaTest, "Uses five physics substeps per robot tick", "[SimArena]") {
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
  CHECK_THAT(b2Body_GetPosition(actualBody).x, WithinULP(b2Body_GetPosition(referenceBody).x, 4));
  CHECK_THAT(b2Body_GetLinearVelocity(actualBody).x,
    WithinULP(b2Body_GetLinearVelocity(referenceBody).x, 4));
  CHECK(std::abs(b2Body_GetPosition(actualBody).x - b2Body_GetPosition(coarseBody).x) > 0.001f);
  b2DestroyWorld(reference);
  b2DestroyWorld(coarse);
}

TEST_CASE_METHOD(
  ArenaTest, "Arena step does not advance HAL run commands or write sensors", "[SimArena]") {
  const auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  DrivebaseProbe subsystem{body};
  int executions = 0;
  auto command = wpi::cmd::Run([&] { ++executions; }, {&subsystem});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  b2Body_SetLinearVelocity(body, {1.0f, 0.0f});
  const auto halTime = wpi::RobotController::GetTime();
  _arena.Step();
  CHECK(wpi::RobotController::GetTime() == halTime);
  CHECK(executions == 0);
  CHECK(subsystem.simulationCalls == 0);
  CHECK(subsystem.GetDistance() == 0.0);
  CHECK_THAT(b2Body_GetPosition(body).x, WithinAbs(0.020f, 1e-6f));
  command.Cancel();
}

TEST_CASE_METHOD(
  ArenaTest, "Subsystem owns sensor feedback and consumes previous arena state", "[SimArena]") {
  const auto body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  DrivebaseProbe subsystem{body};
  auto command = wpi::cmd::Run([&] { subsystem.requestedSpeed = 1.0f; }, {&subsystem});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  Step();  // Subsystem runs before Execute, so it still applies zero speed.
  CHECK(subsystem.simulationCalls == 1);
  CHECK(b2Body_GetPosition(body).x == 0.0f);
  Step();  // Subsystem applies speed, then the arena moves the body.
  CHECK_THAT(b2Body_GetPosition(body).x, WithinAbs(0.020f, 1e-6f));
  CHECK(subsystem.GetDistance() == 0.0);
  Step();  // The subsystem copies the previous world position into its encoder.
  CHECK_THAT(subsystem.GetDistance(), WithinAbs(0.020, 0.0001));
  CHECK_THAT(b2Body_GetPosition(body).x, WithinAbs(0.040f, 1e-6f));
  CHECK(subsystem.simulationCalls == 3);
  command.Cancel();
}

TEST_CASE_METHOD(ArenaTest, "Arena reset only replaces world and events", "[SimArena]") {
  ProbeSubsystem subsystem;
  auto command = wpi::cmd::Run([] {}, {&subsystem});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  const auto oldWorld = ArenaAccess::GetWorld(_arena);
  const auto oldBody = AddBox(oldWorld, 0.0f);
  int polls = 0;
  wpi::cmd::CommandScheduler::GetInstance().GetDefaultButtonLoop()->Bind([&] { ++polls; });
  StepTicks(3);
  _arena.Reset();
  CHECK(command.IsScheduled());
  CHECK(wpi::RobotState::IsEnabled());
  CHECK(_session.GetElapsedNanoseconds() == 60'000'000);
  CHECK_FALSE(b2World_IsValid(oldWorld));
  CHECK_FALSE(b2Body_IsValid(oldBody));
  CHECK(b2World_GetCounters(ArenaAccess::GetWorld(_arena)).bodyCount == 0);
  CHECK(_arena.GetCurrentTick() == 0u);
  CHECK(_arena.GetEvents().empty());
  Step();
  CHECK(subsystem.periodicCalls == 4);
  CHECK(polls == 4);
  CHECK(_arena.GetEvents().front().sequence == 0u);
  _session.Reset();
}

TEST_CASE_METHOD(
  ArenaTest, "Harness reset removes world commands bindings registrations and time", "[SimArena]") {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto command = wpi::cmd::RunEnd([] {}, [&] { interrupted = true; }, {&subsystem});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  const auto oldBody = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  int polls = 0;
  wpi::cmd::CommandScheduler::GetInstance().GetDefaultButtonLoop()->Bind([&] { ++polls; });
  StepTicks(3);
  ResetSimulation();
  CHECK(interrupted);
  CHECK_FALSE(command.IsScheduled());
  CHECK_FALSE(b2Body_IsValid(oldBody));
  CHECK(_arena.GetCurrentTick() == 0u);
  CHECK(_session.GetElapsedNanoseconds() == 0);
  CHECK(_arena.GetEvents().empty());
  CHECK(wpi::RobotState::IsDisabled());
  Step();
  CHECK(polls == 3);
  CHECK(subsystem.periodicCalls == 3);
}

TEST_CASE_METHOD(
  ArenaTest, "Harness cancels default commands and prevents rescheduling from end", "[SimArena]") {
  ProbeSubsystem subsystem;
  bool interrupted = false;
  auto replacement = wpi::cmd::Run([] {});
  subsystem.SetDefaultCommand(wpi::cmd::RunEnd([] {},
    [&] {
      interrupted = true;
      wpi::cmd::CommandScheduler::GetInstance().Schedule(replacement);
    },
    {&subsystem}));
  Step();
  CHECK(subsystem.GetDefaultCommand()->IsScheduled());
  ResetSimulation();
  CHECK(interrupted);
  CHECK_FALSE(replacement.IsScheduled());
  CHECK(subsystem.GetDefaultCommand() == nullptr);
  Step();
  CHECK(subsystem.periodicCalls == 1);
}

TEST_CASE_METHOD(ArenaTest, "Command timeouts use harness time", "[SimArena]") {
  auto command = wpi::cmd::Wait(wpi::units::second_t{0.090});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  StepTicks(4);
  CHECK(command.IsScheduled());
  Step();
  CHECK_FALSE(command.IsScheduled());
  CHECK(_session.GetElapsedNanoseconds() == 100'000'000);
}

TEST_CASE_METHOD(ArenaTest, "Harness requires reset after recursive or failed tick", "[SimArena]") {
  CHECK_THROWS_AS(_session.Step([&] { Step(); }), std::logic_error);
  CHECK_THROWS_AS(Step(), std::logic_error);
  ResetSimulation();
  CHECK_THROWS_AS(_session.Step([&] { _session.Reset(); }), std::logic_error);
  ResetSimulation();
  CHECK_THROWS_AS(
    _session.Step([] { throw std::runtime_error("subsystem failure"); }), std::runtime_error);
  CHECK_THROWS_AS(Step(), std::logic_error);
  ResetSimulation();
  CHECK_NOTHROW(Step());
}

TEST_CASE_METHOD(
  ArenaTest, "Owns event text and uses HAL timestamp independently of step count", "[SimArena]") {
  const auto startTime = wpi::Timer::GetTimestamp();
  std::string name = "created";
  _arena.RecordEvent(name);
  name = "changed";
  wpi::sim::StepTimingAsync(wpi::units::second_t{0.125});
  LoggedRobot::MarkLoopStart();
  _arena.Step();
  _arena.RecordEvent("physics-complete");
  CHECK(_arena.GetEvents()[0].name == "created");
  CHECK(_arena.GetEvents()[0].time == startTime);
  CHECK(_arena.GetEvents()[1].sequence == 1u);
  CHECK(_arena.GetEvents()[1].tick == 1u);
  CHECK_THAT((_arena.GetEvents()[1].time - startTime).value(), WithinAbs(0.125, 1e-6));
  _arena.Reset();
  CHECK(_arena.GetCurrentTick() == 0u);
  CHECK(_session.GetElapsedNanoseconds() == 125'000'000);
  CHECK_THROWS_AS(_arena.RecordEvent(""), std::invalid_argument);
}

TEST_CASE_METHOD(
  ArenaTest, "Arena allows running HAL clock but harness requires paused clock", "[SimArena]") {
  wpi::sim::ResumeTiming();
  CHECK_NOTHROW(_arena.Step());
  CHECK_FALSE(wpi::sim::IsTimingPaused());
  CHECK_THROWS_AS(Step(), std::logic_error);
  ResetSimulation();
  CHECK_NOTHROW(Step());
}

TEST_CASE("Arena lifecycle preserves scheduler driver station and clock", "[SimArena]") {
  SimulationTestSession session;
  wpi::sim::StepTiming(wpi::units::second_t{0.5});
  LoggedRobot::MarkLoopStart();
  wpi::sim::DriverStationSim::SetDsAttached(true);
  wpi::sim::DriverStationSim::SetEnabled(true);
  wpi::sim::DriverStationSim::NotifyNewData();
  int executions = 0;
  int polls = 0;
  class EmptySubsystem : public wpi::cmd::SubsystemBase {};
  EmptySubsystem subsystem;
  auto command = wpi::cmd::Run([&] { ++executions; }, {&subsystem});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  auto& scheduler = wpi::cmd::CommandScheduler::GetInstance();
  scheduler.GetDefaultButtonLoop()->Bind([&] { ++polls; });
  b2WorldId world{};
  b2BodyId body{};
  {
    SimArena arena;
    world = ArenaAccess::GetWorld(arena);
    body = AddBox(world, 0.0f);
    arena.Step();
  }
  CHECK_FALSE(b2World_IsValid(world));
  CHECK_FALSE(b2Body_IsValid(body));
  CHECK_FALSE(SimArena::HasActive());
  CHECK(command.IsScheduled());
  CHECK(wpi::RobotState::IsEnabled());
  CHECK(wpi::sim::IsTimingPaused());
  CHECK(session.GetElapsedNanoseconds() == 500'000'000);
  CHECK(executions == 0);
  scheduler.Run();
  CHECK(executions == 1);
  CHECK(polls == 1);
  session.Shutdown();
}

TEST_CASE("Harness teardown restores timing mode and cancels commands", "[SimArena]") {
  for (bool paused : {false, true}) {
    if (paused) {
      wpi::sim::PauseTiming();
    } else {
      wpi::sim::ResumeTiming();
    }
    bool interrupted = false;
    auto command = wpi::cmd::RunEnd([] {}, [&] { interrupted = true; });
    {
      SimulationTestSession session;
      wpi::sim::DriverStationSim::SetDsAttached(true);
      wpi::sim::DriverStationSim::SetEnabled(true);
      wpi::sim::DriverStationSim::NotifyNewData();
      wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
      CHECK_THROWS_AS(SimulationTestSession{}, std::logic_error);
    }
    CHECK(interrupted);
    CHECK_FALSE(command.IsScheduled());
    CHECK(wpi::sim::IsTimingPaused() == paused);
  }
  wpi::sim::ResumeTiming();
}

TEST_CASE_METHOD(
  ArenaTest, "Shutdown is idempotent and old arena cannot disturb new session", "[SimArena]") {
  _arena.Shutdown();
  CHECK_FALSE(SimArena::HasActive());
  CHECK_THROWS_AS(_arena.Step(), std::logic_error);
  CHECK_THROWS_AS(_arena.Reset(), std::logic_error);
  SimArena next;
  _arena.Shutdown();
  CHECK(&SimArena::GetInstance() == &next);
  CHECK_NOTHROW(next.Step());
}

// Catch2 destroys these members before ArenaTest's destructor runs,
// so cancel commands here while the subsystem still exists.
class OwnedSubsystemTest : public ArenaTest {
 protected:
  ~OwnedSubsystemTest() {
    _session.Shutdown();
    CHECK(_interrupted);
    CHECK(&SimArena::GetInstance() == &_arena);
    CHECK_FALSE(_command->IsScheduled());
    CHECK(b2Body_IsValid(_body));
    b2DestroyBody(_body);
  }
  ProbeSubsystem _subsystem;
  b2BodyId _body = AddBox(ArenaAccess::GetWorld(_arena), 0.0f);
  bool _interrupted = false;
  std::optional<wpi::cmd::CommandPtr> _command;
};

TEST_CASE_METHOD(OwnedSubsystemTest,
  "Derived fixture cancels commands before its members are destroyed", "[SimArena]") {
  _command.emplace(wpi::cmd::RunEnd([] {},
    [&] {
      CHECK(&SimArena::GetInstance() == &_arena);
      _subsystem.output = 0;
      _interrupted = true;
    },
    {&_subsystem}));
  wpi::cmd::CommandScheduler::GetInstance().Schedule(*_command);
  Step();
  REQUIRE(_command->IsScheduled());
}

TEST_CASE("Robot loop steps arena after the scheduler", "[SimArena]") {
  SimulationTestSession session;
  SimArena arena;
  wpi::sim::DriverStationSim::SetDsAttached(true);
  wpi::sim::DriverStationSim::SetEnabled(true);
  wpi::sim::DriverStationSim::NotifyNewData();
  {
    arena.ConfigureBounds({{0_m, 0_m}, {icGeometry::FIELD_LENGTH, icGeometry::FIELD_WIDTH}, {}});
    Robot robot;
    auto& drivebase = SubDrivebase::GetInstance();
    PoseHandler::GetInstance().Initialize(drivebase.GetSwervePositions());
    wpi::cmd::CommandScheduler::GetInstance().UnregisterSubsystem(&drivebase);
    wpi::cmd::CommandScheduler::GetInstance().UnregisterSubsystem(&SubVision::GetInstance());
    wpi::cmd::CommandScheduler::GetInstance().RegisterSubsystem(&drivebase);
    wpi::cmd::CommandScheduler::GetInstance().RegisterSubsystem(&SubVision::GetInstance());
    ProbeSubsystem subsystem;
    const auto body = arena.CreateBody({.layer = CollisionLayer::ROBOT}, {2_m, 2_m, 0_deg});
    int executions = 0;
    auto command = wpi::cmd::Run(
      [&] {
        ++executions;
        CHECK(arena.GetCurrentTick() == static_cast<std::uint64_t>(executions - 1));
        CHECK(subsystem.periodicCalls == executions);
        arena.RecordEvent("command");
        arena.SetBodyVelocity(body, {1_mps, 0_mps, 0_deg_per_s});
      },
      {&subsystem});
    wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
    for (int tick = 1; tick <= 3; ++tick) {
      session.Step([&] { robot.RunLoop(); });
      CHECK(arena.GetCurrentTick() == static_cast<std::uint64_t>(tick));
      CHECK(executions == tick);
      CHECK(subsystem.periodicCalls == tick);
      CHECK(session.GetElapsedNanoseconds() == tick * 20'000'000LL);
      CHECK_THAT(arena.GetBodyState(body).pose.X().value(), WithinAbs(2.0 + tick * 0.020, 1e-5));
    }
    const std::vector<std::string> expected{"periodic", "simulation", "command"};
    REQUIRE(arena.GetEvents().size() == 9u);
    for (std::size_t index = 0; index < arena.GetEvents().size(); ++index) {
      CHECK(arena.GetEvents()[index].name == expected[index % 3]);
      CHECK(arena.GetEvents()[index].tick == index / 3);
    }
    command.Cancel();
    wpi::sim::ResumeTiming();
    robot.RunLoop();
    CHECK_FALSE(wpi::sim::IsTimingPaused());
    CHECK(arena.GetCurrentTick() == 4u);
    session.Shutdown();
  }
  CHECK(&SimArena::GetInstance() == &arena);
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
  const auto startTime = wpi::Timer::GetTimestamp();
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
  CHECK(session.GetElapsedNanoseconds() == 15'000'000'000);
  ScenarioResult result{{arena.GetEvents().begin(), arena.GetEvents().end()},
    b2Body_GetPosition(moving), b2Body_GetLinearVelocity(moving)};
  // WPILib's simulated clock keeps counting between sessions, so make event
  // times relative to this run's start before comparing runs. Round to whole
  // microseconds (the clock's resolution) to remove tiny subtraction errors.
  for (auto& event : result.events) {
    const double microseconds = std::round((event.time - startTime).value() * 1e6);
    event.time = wpi::units::second_t{microseconds / 1e6};
  }
  session.Shutdown();
  return result;
}

void ExpectEquivalent(const ScenarioResult& first, const ScenarioResult& second) {
  CHECK(first.events == second.events);
  CHECK_THAT(first.position.x, WithinAbs(second.position.x, 1e-6f));
  CHECK_THAT(first.position.y, WithinAbs(second.position.y, 1e-6f));
  CHECK_THAT(first.velocity.x, WithinAbs(second.velocity.x, 1e-6f));
  CHECK_THAT(first.velocity.y, WithinAbs(second.velocity.y, 1e-6f));
}

TEST_CASE("Repeated and reversed scenarios have equivalent state and event order", "[SimArena]") {
  const auto firstA = RunScenario(1.0f);
  const auto firstB = RunScenario(2.0f);
  const auto reversedB = RunScenario(2.0f);
  const auto reversedA = RunScenario(1.0f);
  ExpectEquivalent(firstA, reversedA);
  ExpectEquivalent(firstB, reversedB);
  CHECK(firstA.events != firstB.events);
  CHECK_THAT(firstA.position.x, WithinAbs(2.0f, 0.02f));
  CHECK_THAT(firstA.velocity.x, WithinAbs(0.0f, 1e-5f));
  bool sawContact = false;
  for (const auto& event : firstA.events) {
    sawContact |= event.name == "contact-begin";
  }
  CHECK(sawContact);
}

}  // namespace
}  // namespace simulation
