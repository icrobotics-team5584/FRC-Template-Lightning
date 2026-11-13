#include "utilities/logging/Backends.h"
#include "utilities/logging/LoopTimestampedTelemetryBackend.h"
#include "utilities/replay/Playback.h"
#include "utilities/replay/Replay.h"

#include <wpi/backend/DataLogTelemetryBackend.hpp>
#include <wpi/datalog/DataLogReader.hpp>
#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/nt/ntcore_cpp.hpp>
#include <wpi/telemetry/DiscardTelemetryBackend.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>
#include <wpi/util/MemoryBuffer.hpp>

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <photon/dataflow/structures/Packet.h>
#include <string>
#include <system_error>
#include <vector>

#include "CameraTestHelpers.h"
#include "devices/DeviceRegistry.h"
#include "devices/ICCamera.h"

namespace {

using namespace cameraTest;
using Catch::Matchers::WithinAbs;

// Sends telemetry to a log file for as long as it exists, in the way LoggedRobot does.
class TelemetryLogFile {
 public:
  explicit TelemetryLogFile(const std::string& filePath) : _log(filePath, _ec) {
    REQUIRE_FALSE(_ec);
    wpi::telemetry::TelemetryRegistry::RegisterBackend(
      "", std::make_shared<logging::backends::LoopTimestampedTelemetryBackend>(
            std::make_shared<wpi::backend::DataLogTelemetryBackend>(
              _log, logging::backends::TELEMETRY_ROOT)));
  }

  ~TelemetryLogFile() {
    // Switched away first, as switching finishes this log file's entries.
    wpi::telemetry::TelemetryRegistry::RegisterBackend(
      "", std::make_shared<wpi::telemetry::DiscardTelemetryBackend>());
    logging::backends::SetLoopTimestamp(-1_us);
    _log.Flush();
  }

  // Starts a loop, like LoggedRobot::MarkLoopStart().
  void StartLoop() {
    _time += 20000;
    logging::backends::SetLoopTimestamp(wpi::units::microsecond_t{static_cast<double>(_time)});
    wpi::telemetry::KeepDuplicates(logging::backends::LOOP_TIMESTAMP_NAME);
    wpi::telemetry::Log(logging::backends::LOOP_TIMESTAMP_NAME, _time);
  }

 private:
  std::error_code _ec;
  wpi::log::DataLogWriter _log;
  int64_t _time{0};
};

// Lists every entry name in a log file.
std::vector<std::string> ReadEntryNames(const std::string& filePath) {
  auto buffer = wpi::util::MemoryBuffer::GetFile(filePath);
  REQUIRE(buffer);
  wpi::log::DataLogReader reader{std::move(*buffer)};
  std::vector<std::string> names;
  for (const wpi::log::DataLogRecord& record : reader) {
    wpi::log::StartRecordData start;
    if (record.IsStart() && record.GetStartData(&start)) {
      names.emplace_back(start.name);
    }
  }
  return names;
}

// Devices left over from other tests can report their own fields as missing, so this only looks at
// the camera's fields.
bool IsCameraFieldMissing(std::string_view cameraName) {
  const std::string reportPath = MakeReportPath(cameraName);
  for (const std::string& field : replay::GetMissingFields()) {
    if (field.starts_with(reportPath)) {
      return true;
    }
  }
  return false;
}

bool Contains(const std::vector<std::string>& names, const std::string& name) {
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

TEST_CASE("A result packs and unpacks to an equal result", "[ICCamera]") {
  const photon::PhotonPipelineResult result = MakeMultiTagResult(7);
  photon::Packet packet{PackResult(result)};
  CHECK(packet.Unpack<photon::PhotonPipelineResult>() == result);
}

TEST_CASE("A new camera has an empty report", "[ICCamera]") {
  devices::ICCamera camera{"ICCameraTestNew", Transform3d{}};
  CHECK_FALSE(camera.IsConnected());
  CHECK(camera.GetResults().empty());
}

// Goes through NetworkTables, the same way results reach the camera on a real robot.
TEST_CASE("A sim camera reads no results, one result and several", "[ICCamera]") {
  devices::ICCamera camera{"ICCameraTestSim", Transform3d{}};

  devices::registry::UpdateAllReports();
  CHECK(camera.GetResults().empty());

  camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(1));
  devices::registry::UpdateAllReports();
  REQUIRE(camera.GetResults().size() == 1);
  CHECK(camera.GetResults()[0].SequenceID() == 1);
  CHECK(camera.IsConnected());

  camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(2));
  camera.GetCamSim()->SubmitProcessedFrame(MakeEmptyResult(3));
  camera.GetCamSim()->SubmitProcessedFrame(MakeMultiTagResult(4));
  devices::registry::UpdateAllReports();
  REQUIRE(camera.GetResults().size() == 3);
  CHECK(camera.GetResults()[0].SequenceID() == 2);
  CHECK(camera.GetResults()[2].SequenceID() == 4);

  // Results are only reported on the loop they arrive.
  devices::registry::UpdateAllReports();
  CHECK(camera.GetResults().empty());
}

// photonlib subtracts the latency twice, so without ICCamera's correction this reads 10 ms too old.
TEST_CASE("A camera's result is stamped with the time its frame was captured", "[ICCamera]") {
  devices::ICCamera camera{"ICCameraTestCapture", Transform3d{}};

  const int64_t receiveNanos = wpi::nt::Now();
  camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(1), receiveNanos);
  devices::registry::UpdateAllReports();

  REQUIRE(camera.GetResults().size() == 1);
  // The test result has a latency of 10 ms.
  const double expected = static_cast<double>(receiveNanos) * 1e-9 - 0.01;
  CHECK_THAT(camera.GetResults()[0].GetTimestamp().value(), WithinAbs(expected, 1e-6));
}

TEST_CASE("A camera replays loops with no results, one result and several", "[ICCamera]") {
  const std::string filePath = MakeTempPath("ICCameraTestReplay.wpilog");
  constexpr std::string_view CAMERA_NAME = "ICCameraTestReplay";
  {
    CameraLogWriter log{filePath, CAMERA_NAME};
    log.AppendLoop({}, {});
    log.AppendLoop({MakeSingleTagResult(1)}, {100.0});
    log.AppendLoop(
      {MakeEmptyResult(2), MakeSingleTagResult(3), MakeMultiTagResult(4)}, {100.5, 100.6, 100.7});
    log.AppendLoop({}, {});
    log.Flush();
  }

  {
    ScopedReplay replaying{filePath};
    devices::ICCamera camera{CAMERA_NAME, Transform3d{}};
    CHECK(camera.IsConnected());
    CHECK(camera.GetResults().empty());

    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    REQUIRE(camera.GetResults().size() == 1);
    CHECK(camera.GetResults()[0].SequenceID() == 1);
    // The capture time is the recorded publish time minus the 10 ms latency, not the loop time.
    CHECK_THAT(camera.GetResults()[0].GetTimestamp().value(), WithinAbs(99.99, 1e-6));

    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    REQUIRE(camera.GetResults().size() == 3);
    CHECK(camera.GetResults()[0].SequenceID() == 2);
    CHECK(camera.GetResults()[1].SequenceID() == 3);
    CHECK(camera.GetResults()[2].SequenceID() == 4);
    REQUIRE(camera.GetResults()[2].MultiTagResult().has_value());
    CHECK(camera.GetResults()[2].GetTargets()[0].GetDetectedCorners().size() == 2);
    CHECK_THAT(camera.GetResults()[2].GetTimestamp().value(), WithinAbs(100.69, 1e-6));

    // The old slots still hold values in the log file, but this loop used none of them.
    replay::ReadNextLoop();
    devices::registry::UpdateAllReports();
    CHECK(camera.GetResults().empty());
    CHECK_FALSE(IsCameraFieldMissing(CAMERA_NAME));
  }
  std::filesystem::remove(filePath);
}

// Unpacking bytes in the wrong layout could read past the end of them, so they aren't unpacked.
TEST_CASE("Replay reports results from another photonlib version as missing", "[ICCamera]") {
  const std::string filePath = MakeTempPath("ICCameraTestWrongType.wpilog");
  constexpr std::string_view CAMERA_NAME = "ICCameraTestWrongType";
  {
    CameraLogWriter log{filePath, CAMERA_NAME};
    log.AppendLoop({MakeSingleTagResult(1)}, {100.0}, "photonstruct:PhotonPipelineResult:oldhash");
    log.Flush();
  }

  {
    ScopedReplay replaying{filePath};
    devices::ICCamera camera{CAMERA_NAME, Transform3d{}};
    CHECK(camera.GetResults().empty());
    REQUIRE(replay::GetMissingFields().size() == 1);
    CHECK(replay::GetMissingFields()[0] == MakeReportPath(CAMERA_NAME) + "results/0");
  }
  std::filesystem::remove(filePath);
}

TEST_CASE("A camera reports the field as missing from a log file without it", "[ICCamera]") {
  const std::string filePath = MakeTempPath("ICCameraTestMissing.wpilog");
  {
    std::error_code ec;
    wpi::log::DataLogWriter log{filePath, ec};
    REQUIRE_FALSE(ec);
    wpi::log::IntegerLogEntry timestamp{log, logging::backends::LOOP_TIMESTAMP_PATH};
    timestamp.Append(20000, 20000000);
    log.Flush();
  }

  {
    ScopedReplay replaying{filePath};
    devices::ICCamera camera{"ICCameraTestMissing", Transform3d{}};
    CHECK(camera.GetResults().empty());
    CHECK_FALSE(camera.IsConnected());
    CHECK(replay::GetMissingFields().size() == 2);
  }
  std::filesystem::remove(filePath);
}

// Logs a real run through telemetry, then replays that log file, covering what the hand-written
// log files above can't: that what the camera logs is what it reads back.
TEST_CASE("A camera replays what it logged", "[ICCamera]") {
  const std::string filePath = MakeTempPath("ICCameraTestRoundTrip.wpilog");
  constexpr std::string_view CAMERA_NAME = "ICCameraTestRoundTrip";
  std::vector<std::vector<photon::PhotonPipelineResult>> liveResults;
  {
    TelemetryLogFile log{filePath};
    log.StartLoop();
    devices::ICCamera camera{CAMERA_NAME, Transform3d{}};
    liveResults.push_back(camera.GetResults());

    auto runLoop = [&](const std::vector<photon::PhotonPipelineResult>& frames) {
      log.StartLoop();
      for (const photon::PhotonPipelineResult& frame : frames) {
        camera.GetCamSim()->SubmitProcessedFrame(frame);
      }
      devices::registry::UpdateAllReports();
      devices::registry::UpdateAllLogs();
      liveResults.push_back(camera.GetResults());
    };
    runLoop({});
    runLoop({MakeSingleTagResult(1)});
    runLoop({MakeSingleTagResult(2), MakeEmptyResult(3), MakeMultiTagResult(4)});
    runLoop({MakeSingleTagResult(5)});
    runLoop({});
    log.StartLoop();
  }

  // AdvantageScope needs the schemas to show a result's fields.
  const std::vector<std::string> names = ReadEntryNames(filePath);
  const std::string hash{photon::SerdeType<photon::PhotonPipelineResult>::GetSchemaHash()};
  CHECK(Contains(names, "/.schema/photonstruct:PhotonPipelineResult:" + hash));
  CHECK(Contains(names, "/.schema/struct:Transform3d"));

  {
    ScopedReplay replaying{filePath};
    devices::ICCamera camera{CAMERA_NAME, Transform3d{}};
    for (size_t loop = 0; loop < liveResults.size(); loop++) {
      INFO("loop " << loop);
      REQUIRE(camera.GetResults().size() == liveResults[loop].size());
      for (size_t i = 0; i < liveResults[loop].size(); i++) {
        const photon::PhotonPipelineResult& replayed = camera.GetResults()[i];
        CHECK(replayed.metadata == liveResults[loop][i].metadata);
        CHECK(replayed.targets == liveResults[loop][i].targets);
        CHECK(replayed.multitagResult == liveResults[loop][i].multitagResult);
        CHECK_THAT(replayed.GetTimestamp().value(),
          WithinAbs(liveResults[loop][i].GetTimestamp().value(), 1e-6));
      }
      replay::ReadNextLoop();
      devices::registry::UpdateAllReports();
    }
    CHECK_FALSE(IsCameraFieldMissing(CAMERA_NAME));
  }
  std::filesystem::remove(filePath);
}

// A person reading the log shouldn't see an old result in a slot that is no longer in use.
TEST_CASE("A camera blanks the slots it stops using", "[ICCamera]") {
  const std::string filePath = MakeTempPath("ICCameraTestBlank.wpilog");
  constexpr std::string_view CAMERA_NAME = "ICCameraTestBlank";
  {
    TelemetryLogFile log{filePath};
    log.StartLoop();
    devices::ICCamera camera{CAMERA_NAME, Transform3d{}};

    log.StartLoop();
    camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(1));
    camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(2));
    camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(3));
    devices::registry::UpdateAllReports();
    devices::registry::UpdateAllLogs();

    log.StartLoop();
    camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(4));
    devices::registry::UpdateAllReports();
    devices::registry::UpdateAllLogs();
    log.StartLoop();
  }

  replay::Playback playback{filePath};
  const std::string reportPath = MakeReportPath(CAMERA_NAME);
  auto unpackSlot = [&](int slot) {
    auto raw = playback.GetRaw(reportPath + "results/" + std::to_string(slot));
    REQUIRE(raw.has_value());
    photon::Packet packet{raw->bytes};
    return packet.Unpack<photon::PhotonPipelineResult>();
  };

  playback.ReadNextLoop();
  playback.ReadNextLoop();
  CHECK(unpackSlot(0).SequenceID() == 1);
  CHECK(unpackSlot(2).SequenceID() == 3);

  playback.ReadNextLoop();
  CHECK(unpackSlot(0).SequenceID() == 4);
  // A blank result's metadata is all zeros, unlike a real frame with no targets, which has times.
  for (int slot : {1, 2}) {
    const photon::PhotonPipelineResult blank = unpackSlot(slot);
    CHECK_FALSE(blank.HasTargets());
    CHECK(blank.metadata.sequenceID == 0);
    CHECK(blank.metadata.captureTimestampNanos == 0);
    CHECK(blank.metadata.publishTimestampNanos == 0);
  }
  std::filesystem::remove(filePath);
}

TEST_CASE("Two cameras can publish the same schemas", "[ICCamera]") {
  devices::ICCamera first{"ICCameraTestFirst", Transform3d{}};
  devices::ICCamera second{"ICCameraTestSecond", Transform3d{}};
  CHECK(second.GetResults().empty());
}

TEST_CASE("A result with no targets can't find the camera's mount position", "[ICCamera]") {
  CHECK_FALSE(devices::ICCamera::CalculateRobotToCamera(MakeEmptyResult(1), Transform3d{}));
}

// The tag is 1 m in front of the robot's centre and the camera sees it 2 m away, so the camera must
// be 1 m behind the robot's centre.
TEST_CASE("A result with a target finds the camera's mount position", "[ICCamera]") {
  const Transform3d robotToTag{1_m, 0_m, 0_m, wpi::math::Rotation3d{}};
  const auto robotToCamera =
    devices::ICCamera::CalculateRobotToCamera(MakeSingleTagResult(1), robotToTag);
  REQUIRE(robotToCamera.has_value());
  CHECK_THAT(robotToCamera->X().value(), WithinAbs(-1, 1e-9));
}
