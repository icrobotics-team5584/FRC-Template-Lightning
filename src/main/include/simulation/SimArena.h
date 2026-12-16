#pragma once

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/units/time.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "simulation/GamePiece.h"

namespace simulation {
namespace detail {
class ArenaAccess;
}

// A named event with its order, completed step count, and WPILib timestamp.
struct SimEvent {
  std::uint64_t sequence;
  std::uint64_t tick;
  wpi::units::second_t time;
  std::string name;

  bool operator==(const SimEvent&) const = default;
};

// Passive rectangle with no drive controller. Velocity is field-relative.
// The default square includes a 30 in frame and 4 in bumpers on each side.
struct OpponentConfig {
  wpi::units::kilogram_t mass{50.0};
  BoxFootprint footprint{wpi::units::meter_t{0.9652}, wpi::units::meter_t{0.9652}};
  ContactMaterial material;
  wpi::math::Pose2d pose;
  wpi::math::ChassisVelocities velocity;
};

class SurfaceZone {
 public:
  virtual ~SurfaceZone() = default;
  virtual bool Contains(const wpi::math::Translation2d& point) const = 0;
  virtual wpi::math::Pose3d Project(const wpi::math::Pose2d& pose) const = 0;
  // Point height for game-piece support; robot projection may average wheel contacts.
  virtual wpi::units::meter_t GetHeight(const wpi::math::Translation2d& point) const {
    return Project(wpi::math::Pose2d{point, {}}).Z();
  }
  virtual void Update(wpi::units::second_t period) {}
};

// The shared 2D simulation world. Use from one thread; only one arena can be active.
// Owns field collisions and game-piece motion. Subsystem/IO models still own
// mechanism motion and sensor publication; they do not each need a world body.
class SimArena final {
 public:
  static constexpr wpi::units::second_t ROBOT_PERIOD{0.020};
  static constexpr int PHYSICS_SUBSTEPS = 5;

  // Creates an empty world. Throws if another arena is active.
  SimArena();
  ~SimArena();
  SimArena(const SimArena&) = delete;
  SimArena& operator=(const SimArena&) = delete;
  SimArena(SimArena&&) = delete;
  SimArena& operator=(SimArena&&) = delete;

  // Returns the active arena, creating one if needed.
  static SimArena& GetInstance();
  static bool HasActive();

  // Advances the world by 20 ms; call once from Robot::SimulationPeriodic().
  // The five solver substeps do not rerun subsystems or commands. HAL time is
  // unchanged; read simulated time with wpi::Timer::GetTimestamp().
  // Does nothing on a real robot. Throws after Shutdown() in simulation.
  void Step();

  // Clears the world, events, and step metrics. Old body handles become invalid.
  // Leaves WPILib state and subsystem models unchanged. Throws after Shutdown().
  void Reset();
  // Releases the world. Safe to call again; this arena cannot be restarted.
  void Shutdown();

  void AddSurface(std::unique_ptr<SurfaceZone> zone);
  // First matching zone supplies the orientation. Outside zones the floor is level.
  wpi::math::Pose3d Project(const wpi::math::Pose2d& pose) const;
  // First matching surface supplies point height. Outside zones the carpet is at zero.
  wpi::units::meter_t GetSurfaceHeight(const wpi::math::Translation2d& point) const;

  // Adds four enclosing walls. Call once before creating bodies, or after Reset().
  // Without bounds the world is open. Bounds must enclose a positive area
  // and fit Box2D's coordinate range, including the enclosing walls.
  // Throws invalid_argument for invalid bounds/material, logic_error if already configured.
  void ConfigureBounds(const FieldBounds& bounds);
  // Copies the type and creates a body at pose. Throws invalid_argument for invalid
  // values or a footprint extending outside configured bounds. Overlaps are allowed.
  BodyHandle CreateBody(const PlanarBodyType& type, const wpi::math::Pose2d& pose);
  // Spawns an undriven robot. Throws invalid_argument for invalid configuration or
  // a footprint touching/overlapping an existing shape (Box2D's 0.5 mm tolerance).
  // Failure leaves the world unchanged.
  BodyHandle CreateOpponent(const OpponentConfig& config);
  // Returns false for removed, foreign, default, or reset handles, including after shutdown.
  bool IsBodyValid(BodyHandle handle) const;
  // Removes a body. Throws invalid_argument for an invalid handle.
  void RemoveBody(BodyHandle handle);
  // Returns completed physics state or the copied type. Invalid handles throw invalid_argument.
  PlanarBodyState GetBodyState(BodyHandle handle) const;
  PlanarBodyType GetBodyType(BodyHandle handle) const;
  // Moves a body to a valid pose and clears its velocity and queued drive input.
  void ResetBodyPose(BodyHandle handle, const wpi::math::Pose2d& pose);
  // Sets field-relative velocity. Grounded pieces continue rolling at the new velocity.
  // Throws for non-finite values or static elements.
  // Travel speed must not exceed the world's Box2D speed limit, including diagonals.
  // Spin must be usable by Box2D; the engine may further limit rotation per step.
  void SetBodyVelocity(BodyHandle handle, const wpi::math::ChassisVelocities& velocity);
  // Queues robot-relative drive input for the next step, leaving completed state readable.
  void SubmitRobotVelocity(BodyHandle handle, const wpi::math::ChassisVelocities& velocity);

  void AddTarget(const ScoreTarget& target);
  int GetScore() const { return _score; }
  // A rejected placement leaves the piece in inventory.
  bool Place(BodyHandle robot, std::string_view name, const wpi::math::Pose3d& release);
  bool Launch(BodyHandle robot, std::string_view name, const wpi::math::Pose3d& pose,
    FlightVelocity velocity);
  void SpawnPiece(const PieceType& type, const wpi::math::Pose2d& pose);
  // Capture in spawn order. Only a nonempty batch starts the robot's cooldown.
  size_t Collect(BodyHandle robot, const Intake& intake);
  size_t CountHeld(BodyHandle robot, std::string_view name = {}) const;
  bool Release(BodyHandle robot, std::string_view name, const wpi::math::Pose2d& pose,
    const wpi::math::ChassisVelocities& velocity = {});
  std::span<const GamePiece> GetPieces() const { return _pieces; }

  // Counts completed physics steps; this is not a separate simulation clock.
  std::uint64_t GetCurrentTick() const { return _tick; }
  // Wall-clock duration of the last physics step, not simulated time.
  wpi::units::second_t GetLastTickWallTime() const { return _lastTickWallTime; }
  // Records the name with WPILib time and the completed step count.
  // Events are explicit annotations, not automatic collision notifications.
  // Copies the name. Throws if it is empty or the arena has been shut down.
  void RecordEvent(std::string_view name);
  // Copy entries you need to keep after recording more events, Reset(), or Shutdown().
  std::span<const SimEvent> GetEvents() const { return _events; }

 private:
  friend class detail::ArenaAccess;
  struct World;
  GamePiece* FindHeld(BodyHandle robot, std::string_view name);
  void Ground(
    GamePiece& piece, const wpi::math::Pose2d& pose, const wpi::math::ChassisVelocities& velocity);
  void Score(GamePiece& piece, ScoreTarget& target);
  void AdvanceFlight(GamePiece& piece, std::span<const Obstacle> obstacles,
    const std::optional<FieldBounds>& bounds);
  wpi::math::Pose2d FindLanding(wpi::units::meter_t radius, double x, double y) const;
  void UpdatePieces(std::span<const Obstacle> obstacles, const std::optional<FieldBounds>& bounds);
  int _score = 0;
  std::vector<ScoreTarget> _targets;
  std::vector<GamePiece> _pieces;
  std::map<std::uint64_t, std::uint64_t> _ready;
  void RequireRunning() const;
  void ValidateVelocity(const wpi::math::ChassisVelocities& velocity) const;

  std::unique_ptr<World> _world;
  std::vector<SimEvent> _events;
  std::uint64_t _tick = 0;
  wpi::units::second_t _lastTickWallTime{0};
  static SimArena* _active;
};

}  // namespace simulation
