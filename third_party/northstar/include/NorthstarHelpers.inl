namespace Northstar {
namespace detail {

inline std::string DeviceRoot(std::string_view id) {
  // Accept either "northstar_0" or "/northstar_0/" without changing the
  // on-wire address.  Device IDs themselves should not contain '/'.
  while (!id.empty() && id.front() == '/') {
    id.remove_prefix(1);
  }
  while (!id.empty() && id.back() == '/') {
    id.remove_suffix(1);
  }
  return "/" + std::string{id};
}

inline std::shared_ptr<wpi::nt::NetworkTable> ConfigTable(std::string_view id) {
  return wpi::nt::NetworkTableInstance::GetDefault().GetTable(DeviceRoot(id) +
                                                                "/config");
}

inline std::shared_ptr<wpi::nt::NetworkTable> OutputTable(std::string_view id) {
  return wpi::nt::NetworkTableInstance::GetDefault().GetTable(DeviceRoot(id) +
                                                                "/output");
}

inline wpi::math::Pose3d DecodePose(const std::vector<double>& data,
                                    std::size_t offset) {
  return wpi::math::Pose3d{
      wpi::units::meter_t{data[offset + 1]},
      wpi::units::meter_t{data[offset + 2]},
      wpi::units::meter_t{data[offset + 3]},
      wpi::math::Rotation3d{wpi::math::Quaternion{
          data[offset + 4], data[offset + 5], data[offset + 6],
          data[offset + 7]}}};
}

}  // namespace detail
namespace NorthstarResults {

inline std::int64_t GetAprilTagFPS(std::string_view id) {
  return detail::OutputTable(id)
      ->GetIntegerTopic("fps_apriltags")
      .Subscribe(0)
      .Get();
}

inline std::int64_t GetObjectDetectionFPS(std::string_view id) {
  return detail::OutputTable(id)
      ->GetIntegerTopic("fps_objdetect")
      .Subscribe(0)
      .Get();
}

}// namespace NorthstarResults

namespace NortstarSetters {
// Configuration setters.  The names and types intentionally match Northstar's
// NT config topics.  Call these once during robot initialization and again any
// time a setting changes.
inline void SetCameraId(std::string_view id, std::string_view cameraId) {
  detail::ConfigTable(id)->GetStringTopic("camera_id").Publish().Set(cameraId);
}

inline void SetCameraResolutionWidth(std::string_view id, std::int64_t pixels) {
  detail::ConfigTable(id)
      ->GetIntegerTopic("camera_resolution_width")
      .Publish()
      .Set(pixels);
}

inline void SetCameraResolutionHeight(std::string_view id, std::int64_t pixels) {
  detail::ConfigTable(id)
      ->GetIntegerTopic("camera_resolution_height")
      .Publish()
      .Set(pixels);
}

inline void SetCameraResolution(std::string_view id, std::int64_t width,
                                std::int64_t height) {
  SetCameraResolutionWidth(id, width);
  SetCameraResolutionHeight(id, height);
}

inline void SetCameraAutoExposure(std::string_view id, std::int64_t value) {
  detail::ConfigTable(id)
      ->GetIntegerTopic("camera_auto_exposure")
      .Publish()
      .Set(value);
}

inline void SetCameraExposure(std::string_view id, std::int64_t value) {
  detail::ConfigTable(id)->GetIntegerTopic("camera_exposure").Publish().Set(value);
}

inline void SetCameraGain(std::string_view id, double value) {
  detail::ConfigTable(id)->GetDoubleTopic("camera_gain").Publish().Set(value);
}

inline void SetCameraDenoise(std::string_view id, double value) {
  detail::ConfigTable(id)->GetDoubleTopic("camera_denoise").Publish().Set(value);
}

inline void SetCameraBalanceRed(std::string_view id, double value) {
  detail::ConfigTable(id)
      ->GetDoubleTopic("camera_balance_red")
      .Publish()
      .Set(value);
}

inline void SetCameraBalanceBlue(std::string_view id, double value) {
  detail::ConfigTable(id)
      ->GetDoubleTopic("camera_balance_blue")
      .Publish()
      .Set(value);
}

inline void SetFiducialSize(std::string_view id, wpi::units::meter_t size) {
  detail::ConfigTable(id)
      ->GetDoubleTopic("fiducial_size_m")
      .Publish()
      .Set(size.value());
}

inline void SetTagLayout(std::string_view id, std::string_view tagLayoutJson) {
  detail::ConfigTable(id)
      ->GetStringTopic("tag_layout")
      .Publish()
      .Set(tagLayoutJson);
}

inline void SetRecording(std::string_view id, bool enabled) {
  detail::ConfigTable(id)->GetBooleanTopic("is_recording").Publish().Set(enabled);
}

inline void SetTimestamp(std::string_view id, std::int64_t timestampMicros) {
  detail::ConfigTable(id)
      ->GetIntegerTopic("timestamp")
      .Publish()
      .Set(timestampMicros);
}

inline void SetEventName(std::string_view id, std::string_view eventName) {
  detail::ConfigTable(id)->GetStringTopic("event_name").Publish().Set(eventName);
}

inline void SetMatchType(std::string_view id, std::int64_t matchType) {
  detail::ConfigTable(id)->GetIntegerTopic("match_type").Publish().Set(matchType);
}

inline void SetMatchNumber(std::string_view id, std::int64_t matchNumber) {
  detail::ConfigTable(id)
      ->GetIntegerTopic("match_number")
      .Publish()
      .Set(matchNumber);
}

/** A negative value removes Northstar's robot-requested FPS cap. */
inline void SetThrottleFPS(std::string_view id, double fps) {
  detail::ConfigTable(id)->GetDoubleTopic("throttle_fps").Publish().Set(fps);
}
} // namespace NorthstarSetters
}  // namespace Northstar
