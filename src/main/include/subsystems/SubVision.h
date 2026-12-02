#pragma once

#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/fields/Field.hpp>
#include <wpi/fields/fields.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/system/Filesystem.hpp>
#include <wpi/util/interpolating_map.hpp>

#include <photon/PhotonCamera.h>
#include <photon/PhotonPoseEstimator.h>
#include <photon/simulation/VisionSystemSim.h>

#include "devices/ICCamera.h"

class SubVision : public wpi::cmd::SubsystemBase {
 public:
  SubVision();
  static SubVision& GetInstance() {
    static SubVision instance;
    return instance;
  }

  void Periodic() override;
  void SimulationPeriodic() override;

  // Returns the latest robot pose recorded by the camera simulator.
  wpi::math::Pose2d GetSimRobotPose();

  // Works out a robot pose from each of this loop's camera results that can see tags, keyed by
  // camera name. Results with no tags gives no pose.
  std::map<std::string, std::vector<photon::EstimatedRobotPose>> CalculatePoseEstimates();

  // Works out a robot pose from each of this loop's results for one camera.
  std::vector<photon::EstimatedRobotPose> CalculatePoseEstimates(const devices::ICCamera& cam);

  std::optional<wpi::units::meter_t> GetAvgDistanceFromCamera(
    const photon::EstimatedRobotPose& est);
  std::optional<int> GetClosestTag(wpi::math::Pose2d currentPose);
  std::optional<wpi::math::Pose2d> GetAprilTagPose(int id);

  double GetDev(wpi::units::meter_t distance);
  bool IsEstimateUsable(const photon::EstimatedRobotPose& est,
    std::optional<wpi::units::meter_t> precomputedDistance = std::nullopt);

 private:
  // Create field layout
  std::string _tagMapFilePath = wpi::filesystem::GetDeployDirectory() + "/2026-rebuilt.json";
  wpi::fields::Field _tagMap{_tagMapFilePath};

  // Create cameras
  devices::ICCamera _cam{"cameraName", wpi::math::Transform3d{}};
  std::vector<devices::ICCamera*> _camList{&_cam};

  // One estimator is shared by every camera. It is pointed at each camera's mount position just
  // before use.
  photon::PhotonPoseEstimator _poseEstimator{_tagMap, wpi::math::Transform3d{}};

  photon::VisionSystemSim _visionSim{"VisionSim"};

  // Deviation table for further distances from tag
  wpi::util::interpolating_map<wpi::units::meter_t, double> _devTable;
};
