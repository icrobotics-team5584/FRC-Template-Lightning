// Telemetry lands in NetworkTables and the log file, every value stamped with the loop timestamp.
#include "utilities/logging/Backends.h"

#include <wpi/datalog/DataLogReader.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/system/Timer.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/units/angle.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <optional>
#include <string>
#include <string_view>

#include "LoggedRobot.h"
#include "harness/Harness.h"

namespace {

// Long enough to stand in for a loop waiting on its CAN frames.
constexpr wpi::units::second_t PART_WAY_THROUGH_A_LOOP = 6_ms;

// What the log file at filePath holds for one path: its first value, and the metadata it started
// with.
struct LoggedValue {
  std::string metadata;
  int64_t timestamp;
  double number;
};

std::optional<LoggedValue> FindFirstValue(const std::string& filePath, std::string_view path) {
  wpi::log::DataLogReader reader{*wpi::util::MemoryBuffer::GetFile(filePath)};
  std::optional<wpi::log::StartRecordData> start;
  for (const wpi::log::DataLogRecord& record : reader) {
    wpi::log::StartRecordData thisStart;
    if (record.IsStart() && record.GetStartData(&thisStart) && thisStart.name == path) {
      start = thisStart;
    } else if (start && !record.IsControl() && record.GetEntry() == start->entry) {
      double number = 0;
      int64_t integer = 0;
      if (!record.GetDouble(&number) && record.GetInteger(&integer)) {
        number = static_cast<double>(integer);
      }
      return LoggedValue{std::string(start->metadata), record.GetTimestamp(), number};
    }
  }
  return std::nullopt;
}

}  // namespace

TEST_CASE("TimerHoldsStillThroughALoop", "[BackendsTest]") {
  LoggedRobot::MarkLoopStart();
  const wpi::units::second_t loopStart = wpi::Timer::GetTimestamp();
  const wpi::units::second_t realStart = wpi::Timer::GetMonotonicTimestamp();

  wpi::sim::StepTiming(PART_WAY_THROUGH_A_LOOP);

  CHECK(wpi::Timer::GetTimestamp() == loopStart);
  CHECK_THAT((wpi::Timer::GetMonotonicTimestamp() - realStart).value(),
    Catch::Matchers::WithinAbs(PART_WAY_THROUGH_A_LOOP.value(), 1e-6));
}
