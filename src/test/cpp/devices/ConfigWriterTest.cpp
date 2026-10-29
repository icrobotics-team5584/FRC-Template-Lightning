// Config writes land in the background, retrying until they do.
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <rev/SparkFlex.h>

#include "devices/ConfigWriter.h"
#include "devices/SparkConfig.h"
#include "devices/SparkMotor.h"
#include "harness/Harness.h"

namespace {

using namespace std::chrono_literals;

TEST_CASE("RetriesAFailedWriteUntilItLands", "[ConfigWriter]") {
  // Declared before the writer, which waits out its running write when destroyed.
  std::atomic<int> attempts = 0;
  std::atomic<bool> canLand = false;
  devices::ConfigWriter writer{"RetryWriter"};

  writer.Queue([&](bool) {
    attempts++;
    return canLand.load();
  });
  // A write that can't land keeps WaitUntilAllLanded from returning true.
  // Waits for a 4th attempt, as attempts counts up before the writer records the failure, and the
  // writer records the 3rd failure before starting the 4th attempt.
  for (int i = 0; i < 100 && attempts < 4; i++) {
    REQUIRE_FALSE(devices::ConfigWriter::WaitUntilAllLanded(20ms));
  }
  writer.UpdateLogs();
  CHECK(harness::telemetry::ReadNumber("RetryWriter/configPending") == 1.0);
  CHECK(harness::telemetry::ReadNumber("RetryWriter/configFailedAttempts") >= 3.0);

  canLand = true;
  harness::WaitForConfigWrites();
  writer.UpdateLogs();
  CHECK(harness::telemetry::ReadNumber("RetryWriter/configPending") == 0.0);
  CHECK(harness::telemetry::ReadNumber("RetryWriter/configFailedAttempts") == 0.0);
}

}  // namespace
