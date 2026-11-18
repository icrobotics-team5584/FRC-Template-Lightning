// A robot base that runs the robot loop itself instead of using TimedRobot's, like AdvantageKit's
// LoggedRobot.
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

  // Sets up a replay of the input log file. What the code does during the replay is logged to
  // replay_<name>, an output log file next to the input log file. Call before the robot is built.
  // If either file won't open, returns false and prints the problem.
  static bool StartReplay(const std::filesystem::path& inputLogFile);

  // Sets the loop timestamp to the current time and logs it, to mark a new loop. Under replay, it
  // uses the recorded time for this loop instead of the current time. Call every loop before
  // anything else is logged, so everything logged after it can be matched to the correct loop.
  static void MarkLoopStart();

  // Makes wpi::Timer::GetTimestamp() return the loop timestamp, so time holds still for a whole
  // loop and code reads the same time live as it does in replay.
  // wpi::Timer::GetMonotonicTimestamp() still reads the real clock, so you can use that to do
  // things like measure how long code takes to run or sample time for high-rate odometry.
  static void SyncTimer();

  // Starts loop 0, so whatever devices read and log while the robot is being built is in the log
  // file, and replays from it.
  LoggedRobot();
  ~LoggedRobot() override;

  // Runs one robot loop: marks its start, runs the mode and periodic functions, then logs the
  // Driver Station. Doesn't move the clock. StartCompetition calls this every loop, and tests call
  // it to step the robot exactly as it runs on the field.
  void RunLoop();

  void StartCompetition() override;
  void EndCompetition() override;

 private:
  // Advances time to the start of the next loop. Live, that means waiting for it. Under replay, it
  // steps the clock straight to the next recorded loop. Returns false once there are no more loops.
  bool AdvanceToNextLoop();
  bool AdvanceToNextLiveLoop();
  bool AdvanceToNextReplayedLoop();

  // Wakes the live loop every LOOP_PERIOD, like TimedRobot's. Invalid under replay.
  HAL_NotifierHandle _notifier{HAL_INVALID_HANDLE};
  // Raw clock time, in nanoseconds.
  int64_t _nextLoopTime{0};
};
