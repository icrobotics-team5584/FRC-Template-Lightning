# Drivebase simulation

Previously, the drivebase used simulated wheel sensors to update a second swerve
pose estimator. Its heading came from the main pose estimate, and the camera
simulator used the second estimator's output. Walls and obstacles had no effect
on that pose.

The drivebase now sends its robot-relative chassis velocity target to the active
arena. Wheel speed limits apply before the request is sent. Once per 20 ms
robot tick, the arena converts that request using the body's actual heading and
steps Box2D with five substeps. Box2D resolves contacts against the field bounds
and other bodies. A body can briefly overlap a wall while Box2D detects and
resolves contact. The resulting pose and field-relative velocity are available
through `SubDrivebase::GetSimState()`.
`PoseHandler::GetSimPose()` reads the same pose directly for PhotonVision.

Each tick begins with device reports and scheduler subsystem updates. During
subsystem simulation, vision and the gyro use the most recently completed physics
pose, and the drivebase submits the velocity requested on the previous command
update. Commands then update their targets, and `Robot::SimulationPeriodic()`
steps the arena. The Pigeon simulation publishes world yaw and projected pitch and roll.
On level ground both tilt angles are zero. The [modified field showcase](FieldSim.md)
uses the same projection for the robot mesh and the gyro.

The normal pose estimate still uses wheel and gyro readings and can accept
vision measurements. Drive-to-pose uses the normal sensor path by default. A
desktop test can construct a drivebase with `SubDrivebase::PoseSource::SIM_WORLD`
to use world pose for drive-to-pose. `SubDrivebase::SetPose()` repositions the
simulated body and resets odometry. Gyro zeroing changes the sensor reference.
Replay reads the recorded device reports.

The simulated robot starts at midfield, uses the configured square bumper
dimensions, and has an estimated mass of 55 kg. The velocity-driven model is for
behavioural tests. Wheel slip, traction forces, ramps, and engineering-grade
timing are outside its scope.
