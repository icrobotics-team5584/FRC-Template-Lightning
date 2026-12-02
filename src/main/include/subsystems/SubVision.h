// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "utilities/ICCamera.h"

#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/fields/Field.hpp>
#include <wpi/fields/fields.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/system/Filesystem.hpp>
#include <wpi/util/interpolating_map.hpp>

#include <photon/PhotonCamera.h>
#include <photon/PhotonPoseEstimator.h>
#include <photon/simulation/VisionSyst/xemSim.h>

class SubVision : public wpi::cmd::SubsystemBase {
 public:
  SubVision();
  static SubVision& GetInstance() {
    static SubVision inst;
    return inst;
  }

  void Periodic() override;
  void SimulationPeriodic() override;
  void UpdateVision();

  std::map<std::string, std::optional<photon::EstimatedRobotPose>> GetPose();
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

  std::vector<ICCamera*> _camList{
    // Add ICCamera objects here
  };

  photon::VisionSystemSim _visionSim{"VisionSim"};

  // Deviation table for further distances from tag
  wpi::util::interpolating_map<wpi::units::meter_t, double> _devTable;
};