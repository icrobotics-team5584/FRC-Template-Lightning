// A robot base that runs its own loop, like AdvantageKit's LoggedRobot. TimedRobot is the usual
// base, but WPILib's loop function calls the mode functions (eg AutonomousInit) before
// RobotPeriodic, and TimedRobot's loop has no place to update the loop timestamp before them.
//
// Live, it runs a loop every 20 ms. Under replay, it runs each loop in the input log file as fast
// as it can, then returns. Either way, it starts logging (see logging::backends), logs the Driver
// Station each loop (see driverStation), and holds wpi::Timer still through each loop.
#pragma once

#include <wpi/framework/IterativeRobotBase.hpp>
#include <wpi/hal/Types.h>

#include <cstdint>
#include <filesystem>

class LoggedRobot : public wpi::IterativeRobotBase {
 public:
  // The time between live loops.
  static constexpr wpi::units::second_t LOOP_PERIOD = 20_ms;

  // Sets up a replay of the input log file, logging what the code does this time to an output log
  // file, replay_<name>, beside it. Call before the robot is built.
  // If either file won't open, returns false and prints the problem.
  static bool StartReplay(const std::filesystem::path& inputLogFile);

  // Marks where a loop starts, in time and in the log file: reads the clock, makes it the loop
  // timestamp, and logs it. Under replay, the loop timestamp is the recorded one instead.
  // Call every loop before anything else is logged, so everything logged after it is filed under
  // this loop.
  static void MarkLoopStart();

  // Makes wpi::Timer::GetTimestamp() return the loop timestamp, so time holds still for a whole
  // loop and code reads the same time live as it does in replay.
  // wpi::Timer::GetMonotonicTimestamp() still reads the real clock, eg to measure how long code
  // takes. On another thread, eg a high-rate odometry thread, wpi::Timer::GetTimestamp() still
  // returns the main loop's timestamp, up to a loop old. Use wpi::Timer::GetMonotonicTimestamp()
  // there.
  static void SyncTimer();

  LoggedRobot();
  ~LoggedRobot() override;

  // Runs one robot loop: marks its start, runs the mode and periodic functions, then logs the
  // Driver Station. Doesn't move the clock. StartCompetition calls this every loop, and tests call
  // it to step the robot exactly as it runs on the field.
  void RunLoop();

  void StartCompetition() override;
  void EndCompetition() override;

 private:
  // Moves time to the start of the next loop. Live, that means waiting for it. Under replay, it
  // steps the clock straight to the next recorded loop. False once there are no more loops.
  bool AdvanceToNextLoop();
  bool AdvanceToNextLiveLoop();
  bool AdvanceToNextReplayedLoop();

  // Wakes the live loop every LOOP_PERIOD, like TimedRobot's. Invalid under replay.
  HAL_NotifierHandle _notifier{HAL_INVALID_HANDLE};
  // Raw clock time, in nanoseconds.
  int64_t _nextLoopTime{0};
};
