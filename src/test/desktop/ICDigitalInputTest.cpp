#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/simulation/DIOSim.hpp>

#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

#include "devices/DeviceRegistry.h"
#include "devices/ICDigitalInput.h"

namespace {

// Clear of the DIO channels the real robot uses.
constexpr int CHANNEL = 5;
constexpr std::string_view INPUT_PATH = "ICDigitalInputTest/Input";

}  // namespace

TEST_CASE("A digital input reads the sim value as soon as it is built", "[ICDigitalInput]") {
  // WPILib's sim sets a new input high, like the pull-up on a real DIO port. The report starts
  // false, so reading true shows the constructor filled it.
  devices::ICDigitalInput input{INPUT_PATH, CHANNEL};
  CHECK(input.Get());
}

// The value only changes once the report updates, so it stays the same within a loop.
TEST_CASE("A digital input reads the new sim value on the next loop", "[ICDigitalInput]") {
  devices::ICDigitalInput input{INPUT_PATH, CHANNEL};

  input.IterateSim(true);
  devices::registry::UpdateAllReports();
  CHECK(input.Get());

  input.IterateSim(false);
  CHECK(input.Get());
  devices::registry::UpdateAllReports();
  CHECK_FALSE(input.Get());
}

TEST_CASE("A digital input rejects a channel that is already used", "[ICDigitalInput]") {
  devices::ICDigitalInput input{INPUT_PATH, CHANNEL};
  CHECK_THROWS_AS(
    devices::ICDigitalInput("ICDigitalInputTest/Second", CHANNEL), std::runtime_error);
}

TEST_CASE("A digital input replays its report", "[ICDigitalInput]") {
  const std::string filePath =
    (std::filesystem::temp_directory_path() / "ICDigitalInputTest.wpilog").string();
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    const std::string reportPath = "Telemetry/" + std::string(INPUT_PATH) + "/report/";
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    wpi::log::BooleanLogEntry value{log, reportPath + "value"};

    auto appendLoop = [&](int64_t time, bool loggedValue) {
      timestamp.Append(time, time * 1000);
      value.Append(loggedValue, time * 1000);
    };
    appendLoop(20000, true);
    appendLoop(40000, false);
    log.Flush();
  }

  // Sets the sim to the opposite of the log, so the checks prove the value came from the log.
  wpi::sim::DIOSim{CHANNEL}.SetValue(false);
  replay::Start(filePath);
  replay::ReadNextLoop();
  {
    devices::ICDigitalInput input{INPUT_PATH, CHANNEL};
    CHECK(input.Get());

    wpi::sim::DIOSim{CHANNEL}.SetValue(true);
    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK_FALSE(input.Get());
  }
  replay::Stop();
}
