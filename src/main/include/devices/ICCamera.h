// One camera running on a PhotonVision coprocessor.
#pragma once

#include <wpi/fields/Field.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>

#include <cstddef>
#include <optional>
#include <photon/PhotonCamera.h>
#include <photon/PhotonPoseEstimator.h>
#include <photon/simulation/PhotonCameraSim.h>
#include <string>
#include <string_view>
#include <vector>

#include "devices/CameraReport.h"
#include "devices/Device.h"

namespace devices {

class ICCamera : public Device {
 public:
  /**
   * Create a camera.
   * @param cameraName The camera's name in the PhotonVision UI and used as the log path.
   * @param botToCam Transform from the robot's center (on the ground) to the camera's focal point.
   * @param tagMap The field tag map.
   */
  ICCamera(std::string_view cameraName, wpi::math::Transform3d botToCam,
    wpi::fields::Field tagMap);

  bool IsConnected() const;
  // Gets every result that arrived since the last loop, oldest first. It's empty on a loop with no
  // new frames, which is normal because a camera runs slower than the robot loop.
  const std::vector<photon::PhotonPipelineResult>& GetResults() const;
  // Gets one robot pose for each result this loop that has a usable view of the tags.
  // Each estimate's timestamp is when its frame was captured, not the loop time.
  // Under replay, these are worked out again from the logged results, using the current botToCam.
  // Single-tag estimates also use the current tag map. Multi-tag estimates don't, because the
  // coprocessor already solved them with the tag layout it had when the log was recorded.
  const std::vector<photon::EstimatedRobotPose>& GetPoseEstimates() const;

  const std::string& GetCamName() const;
  wpi::math::Transform3d GetBotToCam() const;
  photon::PhotonCameraSim* GetCamSim();

  // Works out where the camera is on the robot, from a result that sees a tag at a known spot on
  // the robot. Returns nullopt if the result has no targets.
  static std::optional<wpi::math::Transform3d> CalculateRobotToCamera(
    const photon::PhotonPipelineResult& result, wpi::math::Transform3d robotToTag);

  // Logs the camera position found from this loop's newest result under RobotToCamera/, to help
  // measure botToCam. Nothing else is changed.
  void CalibrateRobotToCamera(wpi::math::Pose2d robotPose, wpi::math::Transform3d robotToTag);

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;

  void UpdatePoseEstimates();

  std::string _camName;
  wpi::math::Transform3d _botToCam;

  photon::PhotonCamera _cam;
  photon::PhotonCameraSim _camSim;
  photon::PhotonPoseEstimator _poseEstimator;

  CameraReport _report{};
  std::vector<photon::EstimatedRobotPose> _poseEstimates;
  // How many results/<slot> entries last loop's log used, so the ones now unused can be blanked.
  size_t _slotsUsedLastLoop{0};
};

}  // namespace devices
