// Replays an input log file: steps through it a loop at a time and reads each device's fields.
//
// ReadNextLoop() should be called once per loop, and every device fills its report from
// that recorded loop instead of asking the hardware.
#pragma once

#include <wpi/units/base.hpp>
#include <wpi/units/time.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <ratio>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace replay {

// Opens an input log file and switches every report over to it.
// Throws if the file cannot be replayed. See Playback.
void Start(std::string_view filePath);

// Leaves replay. Reports come from hardware again.
void Stop();

// True while a playback is in progress, whether or not any loops are left in it.
bool IsActive();

// True once replay has stepped past the last recorded loop. LoggedRobot stops on this.
bool IsFinished();

// Steps to the next recorded loop. Whatever drives replay calls this once per loop, before the
// loop function. Sets IsFinished() when the input log file runs out.
// Does nothing with no playback.
void ReadNextLoop();

// The loop timestamp the input log file holds for the current loop.
// Throws when nothing is being replayed.
wpi::units::microsecond_t GetLoopTimestamp();

// How long after the previous recorded loop the current one started. Zero on the first loop, and
// negative if the input log file's timestamps go backwards.
// Throws when nothing is being replayed.
wpi::units::microsecond_t GetTimeSinceLastLoop();

// Get the number from a field on the current recorded loop.
// Returns nullopt when the field is not found.
std::optional<double> ReadNumberField(std::string_view logPath, std::string_view name);
std::optional<std::string> ReadStringField(std::string_view logPath, std::string_view name);
std::optional<std::vector<double>> ReadNumberArrayField(
  std::string_view logPath, std::string_view name);
// Get the bytes from a field on the current recorded loop, eg a PhotonVision packet.
// Returns nullopt when the field is not found, or was logged under a different type than
// expectedType, because those bytes can't be decoded safely.
std::optional<std::vector<uint8_t>> ReadRawField(
  std::string_view logPath, std::string_view name, std::string_view expectedType);

// A type ReadField can fill from a number: a number, an enum or a wpi::units::* value.
template <typename T>
concept ReplayableNumber =
  std::is_arithmetic_v<T> || std::is_enum_v<T> || requires { typename T::unit_type; };

// Turns a number from the log file back into the type it was logged from.
template <ReplayableNumber T>
T FromRecordedNumber(double recorded) {
  if constexpr (requires { typename T::unit_type; }) {
    // Telemetry logs a wpi::units::* value in SI base units, eg a turn_t in radians.
    using BaseUnit = wpi::units::unit<std::ratio<1>,
      typename wpi::units::traits::unit_traits<typename T::unit_type>::base_unit_type>;
    return wpi::units::unit_t<BaseUnit>{recorded};
  } else if constexpr (std::is_enum_v<T>) {
    return static_cast<T>(static_cast<int>(recorded));
  } else {
    return static_cast<T>(recorded);
  }
}

// Sets value to what a field holds on the current recorded loop, eg
// ReadField("Elevator/Motor/report", "position", position).
// A field the input log file never held is left unchanged and listed by GetMissingFields().
// Throws when nothing is being replayed.
template <ReplayableNumber T>
void ReadField(std::string_view logPath, std::string_view name, T& value) {
  if (const std::optional<double> recorded = ReadNumberField(logPath, name)) {
    value = FromRecordedNumber<T>(*recorded);
  }
}

void ReadField(std::string_view logPath, std::string_view name, std::string& value);

// Fills values from an array field, eg ReadField("driverStation/joysticks/0", "axes", axes).
// Elements past the end of the recorded array are left unchanged.
template <ReplayableNumber T, size_t Size>
void ReadField(std::string_view logPath, std::string_view name, std::array<T, Size>& values) {
  const std::optional<std::vector<double>> recorded = ReadNumberArrayField(logPath, name);
  if (!recorded) {
    return;
  }
  for (size_t i = 0; i < recorded->size() && i < Size; i++) {
    values[i] = FromRecordedNumber<T>((*recorded)[i]);
  }
}

// Field paths the code asked for that the input log file never held. Those fields keep their
// default values, so a dashboard alert names them too.
std::span<const std::string> GetMissingFields();

}  // namespace replay
