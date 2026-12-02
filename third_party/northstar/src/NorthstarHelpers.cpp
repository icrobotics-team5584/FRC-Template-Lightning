#include "northstar/include/NorthsarHelpers.hpp"

namespace Northstar{

namespace NorthstarResults{
/** Returns field-to-camera pose candidates from the latest AprilTag frame. */
NorthstarStructs::PoseEstimate GetLatestCameraPoseEstimate(std::string_view id) {
  const auto observation = detail::OutputTable(id)
                               ->GetDoubleArrayTopic("observations")
                               .Subscribe({})
                               .GetAtomic();
  const auto& data = observation.value;
  NorthstarStructs::PoseEstimate result;
  result.timestampMicros = observation.time;

  if (data.empty()) {
    return result;
  }

  // Packet layout: [candidate count, (error, x, y, z, qw, qx, qy, qz) * N,
  //                 (tag ID, 8 corner angles, distance) * M].
  const auto candidateCount = static_cast<int>(data[0]);
  if (candidateCount < 0 || candidateCount > 2 ||
      data.size() < 1 + static_cast<std::size_t>(candidateCount) * 8) {
    return result;  // Ignore a partial/corrupt packet.
  }
  result.candidates.reserve(candidateCount);
  for (int i = 0; i < candidateCount; ++i) {
    const std::size_t offset = 1 + static_cast<std::size_t>(i) * 8;
    result.candidates.push_back(
        {.pose = detail::DecodePose(data, offset), .reprojectionError = data[offset]});
  }
  return result;
}

/**
 * Converts the latest field-to-camera pose candidates to field-to-robot poses.
 * robotToCamera must be the transform from the robot origin to this camera.
 */
NorthstarStructs::PoseEstimate GetLatestRobotPoseEstimate(
    std::string_view id, const wpi::math::Transform3d& robotToCamera) {
  auto result = GetLatestCameraPoseEstimate(id);
  const auto cameraToRobot = robotToCamera.Inverse();
  for (auto& candidate : result.candidates) {
    candidate.pose = candidate.pose.TransformBy(cameraToRobot);
  }
  return result;
}

/** Returns the tag angle records appended to the latest AprilTag packet.
std::vector<TagAngleObservation> GetLatestTagAngleObservations(
    std::string_view id) {
  const auto data = detail::OutputTable(id)
                        ->GetDoubleArrayTopic("observations")
                        .Subscribe({})
                        .Get();
  std::vector<TagAngleObservation> result;
  if (data.empty()) {
    return result;
  }
  const int candidateCount = static_cast<int>(data[0]);
  if (candidateCount < 0 || candidateCount > 2) {
    return result;
  }
  std::size_t offset = 1 + static_cast<std::size_t>(candidateCount) * 8;
  while (offset + 10 <= data.size()) {
    TagAngleObservation observation;
    observation.tagId = static_cast<int>(data[offset++]);
    for (double& angle : observation.cornerAngles) {
      angle = data[offset++];
    }
    observation.distance = wpi::units::meter_t{data[offset++]};
    result.push_back(observation);
  }
  return result;
}
*/
/** Returns the latest detections; each is class ID, confidence, and 4 corners. */
NorthstarStructs::<ObjectDetection> GetLatestObjectDetections(
    std::string_view id) {
  const auto data = detail::OutputTable(id)
                        ->GetDoubleArrayTopic("objdetect_observations")
                        .Subscribe({})
                        .Get();
  NorthstarStructs::<ObjectDetection> result;
  constexpr std::size_t kValuesPerDetection = 10;
  for (std::size_t offset = 0; offset + kValuesPerDetection <= data.size();
       offset += kValuesPerDetection) {
    ObjectDetection detection;
    detection.classId = static_cast<int>(data[offset]);
    detection.confidence = data[offset + 1];
    for (std::size_t i = 0; i < detection.cornerAngles.size(); ++i) {
      detection.cornerAngles[i] = data[offset + 2 + i];
    }
    result.push_back(detection);
  }
  return result;
}

} // Namespace NorthstarResults

namespace NorthstarSetters{
void ImportTagLayout(std::string_view id, std::string_view filePath) { 
    std::string deployDir = wpi::filesystem::GetDeployDirectory();
    std::string file = std::format("{} {}", deployDir, filePath);
    std::ifstream filestream(file);
    std::stringstream stringBuffer;
    if (filestream){
      stringBuffer << filestream.rdbuf();
      std::string tagLayoutJson = stringBuffer.str();
      NorthstarSetters::SetTagLayout(id, tagLayoutJson);
    }
}
} // Namespace NorthstarSetters
} // Namesapce Northstar