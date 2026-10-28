#pragma once

#include <frc/smartdashboard/Field2d.h>

#include <vector>

#include "simulation/SimArena.h"

namespace simulation {

// A live desktop-simulation piece with dashboard launch controls and a field view.
// The arena owns the physics; this class only sets up and displays the demo body.
class GamePieceDemo final {
 public:
  // Publishes controls and creates a stationary piece. The arena must outlive this demo.
  explicit GamePieceDemo(SimArena& arena);
  ~GamePieceDemo();
  GamePieceDemo(const GamePieceDemo&) = delete;
  GamePieceDemo& operator=(const GamePieceDemo&) = delete;

  // Reads a launch request before stepping physics. Invalid inputs keep the previous piece.
  // Recreates the piece after an arena reset; no scheduler or physics stepping happens here.
  void UpdateControls();
  // Displays the arena's completed body state. Call after the physics step.
  void PublishState();

 private:
  // Replaces the demo piece at its starting pose, preserving it if input validation fails.
  void Launch(double speed, double friction, SolidSphereRollingConfig rolling, bool startRolling,
    double yawSpeed);

  SimArena& _arena;
  BodyHandle _piece;
  frc::Field2d _field;
  std::vector<frc::Pose2d> _trail;
};

}  // namespace simulation
