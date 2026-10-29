// Helpers for unit tests

#pragma once

#include <wpi/units/time.hpp>

#include <optional>
#include <string>
#include <string_view>

namespace harness {

// Setup harness. Call once from main, before running the tests.
void Setup();

// Run the robot's periodic functions for the given duration, 20 ms per loop.
// Waits for config writes to land before each loop.
void RunFor(wpi::units::second_t duration);

// Waits until every config write has landed, as they land in the background. Fails the test if
// that takes over 2 seconds. RunFor already calls this before each loop, so a test only needs it
// to read a config written after its last loop.
void WaitForConfigWrites();

// What telemetry last published to NetworkTables, read back by the path it was logged at, eg
// "Elevator/Motor/report/position". Unit values read back in SI base units, as Telemetry logs
// them.
namespace telemetry {

// A number, integer or boolean, as a double. Empty when nothing is published there.
std::optional<double> ReadNumber(std::string_view path);

// Empty when nothing is published there.
std::string ReadString(std::string_view path);

}  // namespace telemetry

// Logging a run to a log file and replaying it through the same loop.
// A test writes a log file first, then plays it back, both with RunFor.
namespace replay {

// A file path for a test to write a log file to, named after the label. It is in the test binary's
// own logs directory, beside the log files DataLogManager writes.
std::string MakeLogFilePath(std::string_view label);

// Points logging at a fresh log file named after the running test and returns its file path.
// Pass a suffix to write a second log file in the same test, eg a replay's output log file.
std::string StartLogFile(std::string_view suffix = {});

// Flushes and closes the log file, and points logging back at DataLogManager's.
// The file is readable from here on.
void StopLogFile();

// Opens an input log file and switches every report over to it.
void StartPlayback(std::string_view filePath);

// The last number, integer or boolean a closed log file holds for a path, eg
// "Telemetry/Elevator/Motor/config/Slot0/kP". Empty when it holds none.
std::optional<double> ReadLastNumber(std::string_view filePath, std::string_view path);

}  // namespace replay

}  // namespace harness
