// Helpers shared by the tests that make camera results and camera log files.
#pragma once

#include "utilities/logging/Backends.h"
#include "utilities/replay/Replay.h"

#include <wpi/datalog/DataLogWriter.hpp>
#include <wpi/math/geometry/Transform3d.hpp>

#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <filesystem>
#include <photon/PhotonCamera.h>
#include <photon/dataflow/structures/Packet.h>
#include <photon/targeting/PhotonPipelineResult.h>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace cameraTest {

using wpi::math::Transform3d;

// Each test uses its own camera name, so a camera can't pick up results left by another test.
inline std::string MakeReportPath(std::string_view cameraName) {
  return "Telemetry/" + std::string(cameraName) + "/report/";
}

// Turns off the warning that no coprocessor is connected, because these tests never have one.
[[maybe_unused]] inline const bool VERSION_CHECK_OFF = [] {
  photon::PhotonCamera::SetVersionCheckEnabled(false);
  return true;
}();

// Replays a log file from its first loop, and stops the replay even if a test fails partway.
class ScopedReplay {
 public:
  explicit ScopedReplay(const std::string& filePath) {
    replay::Start(filePath);
    replay::ReadNextLoop();
  }
  ~ScopedReplay() { replay::Stop(); }
};

inline photon::PhotonTrackedTarget MakeTarget(int id, wpi::units::meter_t distance) {
  // The braces matter: without them, the fields this leaves unset hold random values.
  photon::PhotonTrackedTarget target{};
  target.fiducialId = id;
  target.objDetectId = -1;
  target.poseAmbiguity = 0.1;
  target.bestCameraToTarget = Transform3d{distance, 0_m, 0_m, wpi::math::Rotation3d{}};
  target.detectedCorners = {photon::TargetCorner{1.0, 2.0}, photon::TargetCorner{3.0, 4.0}};
  return target;
}

// A result from a frame with no tags in view.
inline photon::PhotonPipelineResult MakeEmptyResult(int64_t sequenceId) {
  photon::PhotonPipelineResult result;
  result.metadata.sequenceID = sequenceId;
  result.metadata.captureTimestampNanos = 1000;
  // Sets the latency to 10 ms.
  result.metadata.publishTimestampNanos = 1000 + 10'000'000;
  return result;
}

// A result that sees tag 1 from 2 m away.
inline photon::PhotonPipelineResult MakeSingleTagResult(int64_t sequenceId) {
  photon::PhotonPipelineResult result = MakeEmptyResult(sequenceId);
  result.targets.push_back(MakeTarget(1, 2_m));
  return result;
}

// A result with two tags, where the coprocessor solved the camera to be at x = 1, y = 1.
inline photon::PhotonPipelineResult MakeMultiTagResult(int64_t sequenceId) {
  photon::PhotonPipelineResult result = MakeEmptyResult(sequenceId);
  result.targets.push_back(MakeTarget(1, 2_m));
  result.targets.push_back(MakeTarget(2, 3_m));
  photon::PnpResult solve;
  solve.best = Transform3d{1_m, 1_m, 0_m, wpi::math::Rotation3d{}};
  result.multitagResult = photon::MultiTargetPNPResult{solve, std::vector<int16_t>{1, 2}};
  return result;
}

inline std::vector<uint8_t> PackResult(const photon::PhotonPipelineResult& result) {
  photon::Packet packet;
  packet.Pack(result);
  return packet.GetData();
}

inline std::string MakeTempPath(std::string_view name) {
  return (std::filesystem::temp_directory_path() / name).string();
}

// Writes a log file by hand, one loop at a time, the way a robot would have logged a camera.
class CameraLogWriter {
 public:
  CameraLogWriter(const std::string& filePath, std::string_view cameraName)
    : _reportPath(MakeReportPath(cameraName)), _log(filePath, _ec) {
    REQUIRE_FALSE(_ec);
  }

  void AppendLoop(const std::vector<photon::PhotonPipelineResult>& results,
    const std::vector<double>& receiveTimestamps, std::string_view resultType) {
    _time += 20000;
    _timestamp.Append(_time, _time * 1000);
    _isConnected.Append(true, _time * 1000);
    for (size_t slot = 0; slot < results.size(); slot++) {
      if (_slots.size() <= slot) {
        _slots.emplace_back(_log, _reportPath + "results/" + std::to_string(slot), "", resultType);
      }
      _slots[slot].Append(PackResult(results[slot]), _time * 1000);
    }
    _receiveTimestamps.Append(receiveTimestamps, _time * 1000);
  }

  void AppendLoop(const std::vector<photon::PhotonPipelineResult>& results,
    const std::vector<double>& receiveTimestamps) {
    AppendLoop(results, receiveTimestamps,
      "photonstruct:PhotonPipelineResult:" +
        std::string(photon::SerdeType<photon::PhotonPipelineResult>::GetSchemaHash()));
  }

  void Flush() { _log.Flush(); }

 private:
  std::string _reportPath;
  std::error_code _ec;
  wpi::log::DataLogWriter _log;
  wpi::log::IntegerLogEntry _timestamp{_log, logging::backends::LOOP_TIMESTAMP_PATH};
  wpi::log::BooleanLogEntry _isConnected{_log, _reportPath + "isConnected"};
  wpi::log::DoubleArrayLogEntry _receiveTimestamps{_log, _reportPath + "receiveTimestamps"};
  std::vector<wpi::log::RawLogEntry> _slots;
  int64_t _time{0};
};

}  // namespace cameraTest
