# Terminology

Our own words for the devices, logging and replay code. Use these, not a synonym, so a reader
meets one word per idea. Common FRC words (loop, config, joystick) mean what they usually do.

## Devices

### Report
What a device measured this loop, eg a motor's position. Read from the hardware, or from the input
log file under replay. Code reads the report, not the hardware. What the Driver Station reads each
loop is a report too.

### Responding
A motor report's `isResponding` is true when this loop's read from the device worked. Not the same
as a vendor's `IsConnected()`, which asks the device directly.

### Intent
What the code asked a device to do this loop, eg a motor's position target. Logged, not sent. The
vendor's own request is what gets sent.

### Mechanism units and motor units
**Mechanism units** measure the part the motor drives, eg the intake roller's turns. **Motor
units** are turns of the motor shaft. `gearRatio` in a config is motor turns per mechanism turn.

## Logging

### Loop timestamp
The time the current loop started. For the whole loop, `wpi::Timer::GetTimestamp()` returns it and
every logged value is stamped with it. Under replay it's the recorded one. To time code, use
`wpi::Timer::GetMonotonicTimestamp()`.

### Input log file and output log file
Replay reads the **input log file** and writes the **output log file**, `replay_<name>.wpilog`,
beside it, so the two can be overlaid in AdvantageScope.

### Log path
Where a group of values is logged, eg `Intake` or `Intake/Motor`. The same in NetworkTables and the
log file. Not a file path: that's always called a **file path**.

### Tunable
A value changed from a dashboard while the robot runs, named under a `tunable/` folder, eg
`Intake/tunable/kP`. A **tune** is one such change. It takes effect from the next loop and is
logged, so replay applies it on the same loop.

## Replay

### Recorded loop
One loop as the input log file holds it: a loop timestamp and every value logged after it, up to
the next one.

### Playback
The class that reads a log file one loop at a time. Only `replay` uses it directly.

## Words not to use

| Instead of | Say |
| --- | --- |
| cycle | loop, or recorded loop |
| device path | log path |
| recording (a noun) | log file, or input log file |
| log (meaning the file) | log file |
