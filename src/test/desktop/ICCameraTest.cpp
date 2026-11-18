#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "devices/ICCamera.h"
#include "photon/targeting/PhotonPipelineResult.h"

// photonlib subtracts the latency twice, so without ICCamera's correction this reads 10 ms too old.
// If this test breaks, photonlib have have fixed thier double-subtraction bug.
TEST_CASE("A camera's result is stamped with the time its frame was captured", "[ICCamera]") {
  devices::ICCamera camera{"ICCameraTestCapture", wpi::math::Transform3d{}};

  const int64_t receiveNanos = wpi::nt::Now();
  const int64_t latencyNanos = 10'000'000;  // 10 ms
  photon::PhotonPipelineResult result;
  result.metadata.captureTimestampNanos = 1000;
  result.metadata.publishTimestampNanos = 1000 + latencyNanos;
  camera.GetCamSim()->SubmitProcessedFrame(result, receiveNanos);
  devices::registry::UpdateAllReports();

  REQUIRE(camera.GetResults().size() == 1);
  const int64_t expectedResultTimestampNanos = receiveNanos - latencyNanos;
  const wpi::units::nanosecond_t actualResultTimestamp = camera.GetResults()[0].GetTimestamp();
  constexpr double TOLERANCE_NANOS = 1'000; // 1 microsecond
  CHECK_THAT(
    actualResultTimestamp.value(),
    Catch::Matchers::WithinAbs(expectedResultTimestampNanos, TOLERANCE_NANOS));
}