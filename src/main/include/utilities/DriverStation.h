// Logs the Driver Station's state and every joystick each loop, and puts them back from the input
// log file under replay.
//
// This isn't a device. Devices replay inside RobotPeriodic(), but the loop function picks the
// robot's mode before RobotPeriodic() runs, so a mode change replayed there would land a loop late.
// Instead, the loop calls these functions at fixed points.
#pragma once

namespace driverStation {

// Logs what the Driver Station reads this loop. Call after the loop function, which refreshes it.
void Log();

// Sets WPILib's simulated Driver Station to what was recorded on the current replayed loop.
// Call before the loop function, which reads the Driver Station first to pick the robot's mode.
void Replay();

}  // namespace driverStation
