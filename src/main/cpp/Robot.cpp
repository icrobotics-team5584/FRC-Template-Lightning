// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.h"

#include "utilities/RobotVisualisation.h"
#include "utilities/replay/Replay.h"

#include <wpi/commands2/CommandScheduler.hpp>

#include <string_view>

#include "devices/DeviceRegistry.h"
#include "simulation/SimArena.h"

Robot::Robot() = default;

Robot::Robot(SubDrivebase& drivebase) : m_container{drivebase} {}

void Robot::RobotPeriodic() {
  devices::registry::UpdateAllReports();
  devices::registry::ApplyAllTunes();
  // Subsystems simulate before commands, so new outputs take effect on the next tick.
  wpi::cmd::CommandScheduler::GetInstance().Run();
  RobotVisualisation::GetInstance().Log();
  devices::registry::UpdateAllLogs();
}

void Robot::SimulationPeriodic() {
  // Step after every subsystem has had a chance to submit drive input, even while disabled.
  // Replay reads recorded inputs and has no live physics world.
  if (!replay::IsActive()) {
    simulation::SimArena::GetInstance().Step();
  }
  // The sim has no battery model, so the board always reads a healthy battery.
  _powerDistribution.IterateSim(12_V);
}

void Robot::DisabledInit() {}

void Robot::DisabledPeriodic() {}

void Robot::DisabledExit() {}

void Robot::AutonomousInit() {
  m_autonomousCommand = m_container.GetAutonomousCommand();

  if (m_autonomousCommand) {
    wpi::cmd::CommandScheduler::GetInstance().Schedule(m_autonomousCommand.value());
  }
}

void Robot::AutonomousPeriodic() {}

void Robot::AutonomousExit() {}

void Robot::TeleopInit() {
  if (m_autonomousCommand) {
    m_autonomousCommand->Cancel();
  }
}

void Robot::TeleopPeriodic() {}

void Robot::TeleopExit() {}

void Robot::UtilityInit() {
  wpi::cmd::CommandScheduler::GetInstance().CancelAll();
}

void Robot::UtilityPeriodic() {}

void Robot::UtilityExit() {}

#ifndef RUNNING_WPILIB_TESTS
// Runs the robot. With --log <path>, replays that log file instead.
int main(int argc, char** argv) {
  for (int i = 1; i + 1 < argc; i++) {
    if (std::string_view(argv[i]) == "--log") {
      if (!LoggedRobot::StartReplay(argv[i + 1])) {
        return 1;
      }
      break;
    }
  }
  return wpi::StartRobot<Robot>();
}
#endif
