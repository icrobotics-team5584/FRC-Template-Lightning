#include "utilities/logging/Backends.h"
#include "utilities/logging/ReportFields.h"
#include "utilities/replay/Replay.h"

#include <wpi/backend/DataLogTelemetryBackend.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/telemetry/DiscardTelemetryBackend.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/temperature.hpp>

#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>

namespace {

using Catch::Matchers::WithinAbs;

enum class Mode : uint8_t { OFF, ON, AUTO };

struct InnerReport {
  double speed{0};

  static void ForEachField(auto& report, auto run) { run("speed", report.speed); }
};

// One field of every kind that needs care: a nested list, an enum, a celsius_t, a unit, an array
// and a string.
struct TestReport {
  InnerReport inner{};
  bool flag{false};
  Mode mode{Mode::OFF};
  wpi::units::celsius_t temperature{0};
  wpi::units::turn_t angle{0};
  std::array<double, 3> values{};
  std::string name{};

  static void ForEachField(auto& report, auto run) {
    InnerReport::ForEachField(report.inner, run);
    run("flag", report.flag);
    run("mode", report.mode);
    run("temperature", report.temperature);
    run("angle", report.angle);
    run("values", report.values);
    run("name", report.name);
  }
};

using logging::LogTo;

constexpr std::string_view LOG_PATH = "ReportFieldsTest";

}  // namespace

// Replay depends on every field coming back from the log file under the name it was logged with.
TEST_CASE("A report logged to a log file replays to the same values", "[ReportFields]") {
  const TestReport logged{
    .inner = {.speed = 2.5},
    .flag = true,
    .mode = Mode::AUTO,
    .temperature = 40_degC,
    .angle = 0.25_tr,
    .values = {1, 2, 3},
    .name = "ready",
  };

  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ReportFieldsTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    // Sends only this test's telemetry to the log file, so other tests keep their backends.
    wpi::telemetry::TelemetryRegistry::RegisterBackend(
      LOG_PATH, std::make_shared<wpi::backend::DataLogTelemetryBackend>(
                  log, logging::backends::TELEMETRY_ROOT));

    wpi::log::IntegerLogEntry{log, logging::backends::LOOP_TIMESTAMP_PATH}.Append(20000);
    wpi::telemetry::GetTable(LOG_PATH).Log("report", logged);

    // Switches away before the log file closes, because the backend writes to it.
    wpi::telemetry::TelemetryRegistry::RegisterBackend(
      LOG_PATH, std::make_shared<wpi::telemetry::DiscardTelemetryBackend>());
    log.Flush();
  }

  replay::Start(filePath);
  replay::ReadNextLoop();
  const TestReport replayed = logging::ReplayFrom<TestReport>(std::string(LOG_PATH) + "/report");
  CHECK(replay::GetMissingFields().empty());
  replay::Stop();

  CHECK_THAT(replayed.inner.speed, WithinAbs(2.5, 1e-9));
  CHECK(replayed.flag);
  CHECK(replayed.mode == Mode::AUTO);
  CHECK_THAT(replayed.temperature.value(), WithinAbs(40, 1e-9));
  CHECK_THAT(replayed.angle.value(), WithinAbs(0.25, 1e-9));
  CHECK(replayed.values == std::array<double, 3>{1, 2, 3});
  CHECK(replayed.name == "ready");
}
