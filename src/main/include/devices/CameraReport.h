// The values a PhotonVision camera reports every loop. A device reads hardware into one of these
// once each loop, so we only get one, known sensed value per robot loop.
//
// A camera sends frames at its own rate, so a loop can hold no results, one or several.
#pragma once

#include <photon/targeting/PhotonPipelineResult.h>
#include <vector>

namespace devices {

struct CameraReport {
  // True while the coprocessor is sending heartbeats for this camera.
  bool isConnected{false};
  // Every result that arrived since the last loop, oldest first.
  std::vector<photon::PhotonPipelineResult> results;
};

}  // namespace devices
