#include "subsystems/SubNorthstar.h"

SubNorthstar::SubNorthstar() {
  // Configure hardware here
}

void SubNorthstar::SetSpeed(double speed) {
  // Control actuators here
}

wpi::cmd::CommandPtr SubNorthstar::RunSpeedCommand(double speed) {
  return Run([this, speed] { SetSpeed(speed); })
      .FinallyDo([this] { SetSpeed(0.0); });
}

void SubNorthstar::Periodic() {}

void SubNorthstar::SimulationPeriodic() {}
