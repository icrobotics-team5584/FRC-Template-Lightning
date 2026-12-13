# Drivebase simulation

`PoseHandler` owns the simulated robot body and logs both the estimated pose
and physics pose. The robot starts at midfield on hardware, in simulation,
and during replay.

The drivebase computes robot-relative chassis velocity from measured swerve
module velocities. Module simulation and tuning therefore affect motion.
Once per 20 ms robot tick, `Robot::SimulationPeriodic()` steps the arena with
five Box2D substeps. Contacts with walls and other bodies affect the resulting
pose and velocity. Brief wall overlap can occur while contacts are resolved.

The gyro and PhotonVision use the last completed physics pose. The gyro
publishes world yaw with level-field pitch and roll of zero. Odometry uses
the same field coordinates on both alliances; alliance adjustments apply to
driver controls and target selection. Drive-to-pose always uses the sensor
estimate, as it does on hardware. `SubDrivebase::SetPose()` repositions the
physics body and resets the gyro and odometry. Gyro zeroing changes only the
sensor reference. Replay reads recorded device reports without a physics world.

The body uses the configured square bumper dimensions and an estimated mass
of 55 kg. This velocity-driven model supports behavioural tests. It does not
model wheel slip, traction forces, ramps, or engineering-grade timing.
