#include <photon/PhotonCamera.h>
#include <wpi/hal/HAL.h>

#include <catch2/catch_session.hpp>
#include <string_view>

namespace {

// Listing tests doesn't run them, so it doesn't need the HAL.
bool IsCatchListCommand(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    std::string_view arg{argv[i]};
    if (arg == "--list-tests" || arg == "--list-tags" || arg == "--list-reporters" ||
        arg == "--list-listeners") {
      return true;
    }
  }
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  if (!IsCatchListCommand(argc, argv)) {
    HAL_Initialize();
  }
  // Tests never have a PhotonVision coprocessor, so the camera version check
  // would only print "camera not found" warnings.
  photon::PhotonCamera::SetVersionCheckEnabled(false);
  return Catch::Session().run(argc, argv);
}
