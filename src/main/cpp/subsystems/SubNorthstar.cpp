#include "subsystems/SubNorthstar.h"

SubNorthstar::SubNorthstar() {
  // Configure hardware here

    _devTable.insert(0_m, 0);
  _devTable.insert(0.71_m, 0.002);
  _devTable.insert(1_m, 0.006);
  _devTable.insert(1.5_m, 0.02);
  _devTable.insert(2_m, 0.068);
  _devTable.insert(3_m, 0.060);
  _devTable.insert(4_m, 0.330);
  _devTable.insert(5_m, 0.850);

  for cam
}

void ExampleSubsystem::SetSpeed(double speed) {
  // Control actuators here
}

frc2::CommandPtr ExampleSubsystem::RunSpeedCommand(double speed) {
  return Run([this, speed] { SetSpeed(speed); })
      .FinallyDo([this] { SetSpeed(0.0); });
}

frc2::CommandPtr SubNorthstar::UpdateTags(){
    
}
void ExampleSubsystem::Periodic() {}

void ExampleSubsystem::SimulationPeriodic() {}