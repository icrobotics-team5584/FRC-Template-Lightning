#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <fstream>
#include <sstream>

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Quaternion.hpp>
#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/IntegerTopic.hpp>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/StringTopic.hpp>
#include <wpi/units/length.hpp>
#include <wpi/system/Filesystem.hpp>

namespace Northstar {
namespace NorthstarStructs {
/** One field-to-camera pose candidate reported by Northstar. */
struct PoseCandidate {
  wpi::math::Pose3d pose;
  double reprojectionError = 0.0;
};

/**
 * The latest AprilTag solve.  An empty candidates vector means no pose was
 * available.  A single-tag solve contains two candidates; a multi-tag solve
 * has one.  timestampMicros is the capture timestamp supplied by Northstar.
 */
struct PoseEstimate {
  std::vector<PoseCandidate> candidates;
  std::int64_t timestampMicros = 0;
};

/** Per-tag angle data appended to the AprilTag observation packet. */
struct TagAngleObservation {
  int tagId = -1;
  // Four [horizontal angle, vertical angle] pairs, ordered by detected corner.
  std::array<double, 8> cornerAngles{};
  wpi::units::meter_t distance{0.0};
};

/** One object detection reported by Northstar's object-detection pipeline. */
struct ObjectDetection {
  int classId = -1;
  double confidence = 0.0;
  std::array<double, 8> cornerAngles{};
};
} //namespace NorthstarStructs
namespace detail {

inline std::string DeviceRoot(std::string_view id);
inline std::shared_ptr<wpi::nt::NetworkTable> ConfigTable(std::string_view id);
inline std::shared_ptr<wpi::nt::NetworkTable> OutputTable(std::string_view id);
inline wpi::math::Pose3d DecodePose(const std::vector<double>& data, std::size_t offset);

}  // namespace detail
namespace NorthstarResults {
NorthstarStructs::PoseEstimate GetLatestCameraPoseEstimate(std::string_view id);
NorthstarStructs::PoseEstimate GetLatestRobotPoseEstimate(std::string_view id, const wpi::math::Transform3d& robotToCamera);
NorthstarStructs::<ObjectDetection> GetLatestObjectDetections(std::string_view id);
inline std::int64_t GetAprilTagFPS(std::string_view id);
inline std::int64_t GetObjectDetectionFPS(std::string_view id);
}// namespace NorthstarResults
namespace NortstarSetters {
// Configuration setters.  The names and types intentionally match Northstar's
// NT config topics.  Call these once during robot initialization and again any
// time a setting changes.
inline void SetCameraId(std::string_view id, std::string_view cameraId);
inline void SetCameraResolutionWidth(std::string_view id, std::int64_t pixels);
inline void SetCameraResolutionHeight(std::string_view id, std::int64_t pixels);
inline void SetCameraResolution(std::string_view id, std::int64_t width, std::int64_t height);
inline void SetCameraAutoExposure(std::string_view id, std::int64_t value);
inline void SetCameraExposure(std::string_view id, std::int64_t value);
inline void SetCameraGain(std::string_view id, double value);
inline void SetCameraDenoise(std::string_view id, double value);
inline void SetCameraBalanceRed(std::string_view id, double value);
inline void SetCameraBalanceBlue(std::string_view id, double value);
inline void SetFiducialSize(std::string_view id, wpi::units::meter_t size);
inline void SetTagLayout(std::string_view id, std::string_view tagLayoutJson);
void ImportTagLayout(std::string_view id, std::string_view filePath);
inline void SetRecording(std::string_view id, bool enabled);
inline void SetTimestamp(std::string_view id, std::int64_t timestampMicros);
inline void SetEventName(std::string_view id, std::string_view eventName);
inline void SetMatchType(std::string_view id, std::int64_t matchType);
inline void SetMatchNumber(std::string_view id, std::int64_t matchNumber);
inline void SetThrottleFPS(std::string_view id, double fps);
} // namespace NorthstarSetters
}  // namespace Northstar

#include "northstar/include/NorthstarHelpers.inl" // inline function definitions
