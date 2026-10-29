#pragma once

#include <wpi/backend/NetworkTablesTelemetryBackend.hpp>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableEntry.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>

#include <memory>
#include <string_view>

// Keep existing dashboard keys while using the 2027 NetworkTables/telemetry APIs.
namespace dashboard {
inline auto Table() {
  return wpi::nt::NetworkTableInstance::GetDefault().GetTable("SmartDashboard");
}
inline void PutNumber(std::string_view key, double value) {
  Table()->GetEntry(key).SetDouble(value);
}
inline void PutBoolean(std::string_view key, bool value) {
  Table()->GetEntry(key).SetBoolean(value);
}
inline void PutString(std::string_view key, std::string_view value) {
  Table()->GetEntry(key).SetString(value);
}
inline bool ContainsKey(std::string_view key) {
  return Table()->GetEntry(key).Exists();
}
inline double GetNumber(std::string_view key, double fallback) {
  return Table()->GetEntry(key).GetDouble(fallback);
}
inline bool GetBoolean(std::string_view key, bool fallback) {
  return Table()->GetEntry(key).GetBoolean(fallback);
}
inline std::string GetString(std::string_view key, std::string_view fallback) {
  return Table()->GetEntry(key).GetString(fallback);
}
inline void PutData(std::string_view key, const wpi::telemetry::TelemetryLoggable* value) {
  static const bool registered = [] {
    wpi::telemetry::TelemetryRegistry::RegisterBackend(
      "/SmartDashboard", std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(
                           wpi::nt::NetworkTableInstance::GetDefault(), ""));
    return true;
  }();
  (void)registered;
  wpi::telemetry::GetTable("SmartDashboard").Log(key, *value);
}
}  // namespace dashboard
