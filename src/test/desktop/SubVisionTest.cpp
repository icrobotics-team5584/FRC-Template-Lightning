#include "subsystems/SubVision.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "CameraTestHelpers.h"
#include "devices/DeviceRegistry.h"
#include "devices/ICCamera.h"

namespace {

using namespace cameraTest;
using Catch::Matchers::WithinAbs;

// The camera is 0.5 m in front of the robot's centre.
const Transform3d BOT_TO_CAM{0.5_m, 0_m, 0_m, wpi::math::Rotation3d{}};

}  // namespace

TEST_CASE("Vision gives no pose estimates for a camera with no results", "[SubVision]") {
  devices::ICCamera camera{"SubVisionTestEmpty", BOT_TO_CAM};
  CHECK(SubVision::GetInstance().CalculatePoseEstimates(camera).empty());
}

// A frame with no tags gives no estimate, so there can be fewer estimates than results.
TEST_CASE("Vision estimates a pose from every result with tags", "[SubVision]") {
  devices::ICCamera camera{"SubVisionTestEstimate", BOT_TO_CAM};
  camera.GetCamSim()->SubmitProcessedFrame(MakeSingleTagResult(1));
  camera.GetCamSim()->SubmitProcessedFrame(MakeEmptyResult(2));
  camera.GetCamSim()->SubmitProcessedFrame(MakeMultiTagResult(3));
  devices::registry::UpdateAllReports();
  REQUIRE(camera.GetResults().size() == 3);

  const std::vector<photon::EstimatedRobotPose> estimates =
    SubVision::GetInstance().CalculatePoseEstimates(camera);
  REQUIRE(estimates.size() == 2);

  // Tag 1 faces the -x direction and the camera sees it 2 m straight ahead, so the camera is 2 m
  // further along x than the tag. The robot's centre is another 0.5 m behind the camera.
  const std::optional<wpi::math::Pose2d> tagPose = SubVision::GetInstance().GetAprilTagPose(1);
  REQUIRE(tagPose.has_value());
  const photon::EstimatedRobotPose& singleTag = estimates[0];
  CHECK_THAT(singleTag.estimatedPose.X().value(), WithinAbs(tagPose->X().value() + 2.5, 1e-6));
  CHECK_THAT(singleTag.estimatedPose.Y().value(), WithinAbs(tagPose->Y().value(), 1e-6));
  CHECK(singleTag.strategy == photon::LOWEST_AMBIGUITY);
  CHECK(singleTag.timestamp == camera.GetResults()[0].GetTimestamp());

  // The coprocessor solved the camera at x = 1, y = 1, and the robot is 0.5 m back from that.
  const photon::EstimatedRobotPose& multiTag = estimates[1];
  CHECK_THAT(multiTag.estimatedPose.X().value(), WithinAbs(0.5, 1e-9));
  CHECK_THAT(multiTag.estimatedPose.Y().value(), WithinAbs(1, 1e-9));
  CHECK(multiTag.strategy == photon::MULTI_TAG_PNP_ON_COPROCESSOR);
  CHECK(multiTag.timestamp == camera.GetResults()[2].GetTimestamp());
}

// The estimator is shared, so a camera mustn't pick up the mount position of the camera before it.
TEST_CASE("Vision uses each camera's own mount position", "[SubVision]") {
  devices::ICCamera front{"SubVisionTestFront", BOT_TO_CAM};
  devices::ICCamera back{
    "SubVisionTestBack", Transform3d{-0.5_m, 0_m, 0_m, wpi::math::Rotation3d{}}};
  front.GetCamSim()->SubmitProcessedFrame(MakeMultiTagResult(1));
  back.GetCamSim()->SubmitProcessedFrame(MakeMultiTagResult(1));
  devices::registry::UpdateAllReports();

  const std::vector<photon::EstimatedRobotPose> frontEstimates =
    SubVision::GetInstance().CalculatePoseEstimates(front);
  const std::vector<photon::EstimatedRobotPose> backEstimates =
    SubVision::GetInstance().CalculatePoseEstimates(back);
  REQUIRE(frontEstimates.size() == 1);
  REQUIRE(backEstimates.size() == 1);
  CHECK_THAT(frontEstimates[0].estimatedPose.X().value(), WithinAbs(0.5, 1e-9));
  CHECK_THAT(backEstimates[0].estimatedPose.X().value(), WithinAbs(1.5, 1e-9));
}

// Pose estimates aren't stored in the log file, so a replay works them out again from the results.
TEST_CASE("Replay works out poses again with the current mount position", "[SubVision]") {
  const std::string filePath = MakeTempPath("SubVisionTestRetune.wpilog");
  constexpr std::string_view CAMERA_NAME = "SubVisionTestRetune";
  {
    CameraLogWriter log{filePath, CAMERA_NAME};
    log.AppendLoop({MakeMultiTagResult(1)}, {100.0});
    log.Flush();
  }

  {
    ScopedReplay replaying{filePath};
    const Transform3d movedMount{1_m, 0_m, 0_m, wpi::math::Rotation3d{}};
    devices::ICCamera camera{CAMERA_NAME, movedMount};
    const std::vector<photon::EstimatedRobotPose> estimates =
      SubVision::GetInstance().CalculatePoseEstimates(camera);
    REQUIRE(estimates.size() == 1);
    CHECK_THAT(estimates[0].estimatedPose.X().value(), WithinAbs(0, 1e-9));
  }
  std::filesystem::remove(filePath);
}
