// The Driver Station's state and every joystick: logged every loop, and put back from the input log
// file under replay.
//
// Not a device. Devices replay inside RobotPeriodic(), but the loop function picks the robot's mode
// before RobotPeriodic() runs, so a mode change replayed there would land a loop late. The loop
// calls these at fixed points instead.
#pragma once

namespace driverStation {

// Logs what the Driver Station reads this loop. Call after the loop function, which refreshes it.
void Log();

// Sets WPILib's simulated Driver Station to what was recorded on the current replayed loop.
// Call before the loop function, which reads the Driver Station first to pick the robot's mode.
void Replay();

}  // namespace driverStation
