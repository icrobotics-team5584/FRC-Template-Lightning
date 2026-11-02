#include "utilities/logging/LoggedTunableBackend.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryBackend.hpp>
#include <wpi/telemetry/TelemetryEntry.hpp>
#include <wpi/tunables/TunableConfig.hpp>
#include <wpi/tunables/TunableRegistry.hpp>
#include <wpi/tunables/detail/TunableDetail.hpp>
#include <wpi/tunables/detail/TunableMember.hpp>

#include <utility>

namespace logging::backends {

namespace {

using TunableInfo = wpi::tunables::TunableRegistry::TunableInfo;
using TunableType = wpi::tunables::detail::TunableTypeValue;
using TunableValue = LoggedTunableBackend::TunableValue;

// GetValue and SetValue are how WPILib's NetworkTables backend reads and writes a tunable. They use
// WPILib's internal types, which may change between alphas.
template <typename T>
const T& GetValue(const TunableInfo& info) {
  if (info.type == wpi::tunables::detail::GetTunableTypeValue<T, false>()) {
    return static_cast<wpi::tunables::detail::TunableValueBase<T>*>(info.tunable)->Get();
  }
  // A member tunable, eg a PIDController's gain, reads from the object it belongs to.
  return static_cast<wpi::tunables::detail::TunableMemberValueBase<T>*>(info.tunable)
    ->Get(info.config->parent);
}

template <typename T>
void SetValue(const TunableInfo& info, T value) {
  if (info.type == wpi::tunables::detail::GetTunableTypeValue<T, false>()) {
    static_cast<wpi::tunables::detail::TunableValueBase<T>*>(info.tunable)->Set(std::move(value));
  } else {
    static_cast<wpi::tunables::detail::TunableMemberValueBase<T>*>(info.tunable)
      ->Set(info.config->parent, std::move(value));
  }
}

bool IsString(TunableType type) {
  return type == TunableType::STRING || type == TunableType::MEMBER_STRING;
}

// Empty for a type this backend doesn't log, eg an array or a struct, or for a tunable that no
// longer exists, which GetTunable() returns as UNKNOWN.
std::optional<TunableValue> ReadTunable(const TunableInfo& info) {
  switch (info.type) {
    case TunableType::BOOLEAN:
    case TunableType::MEMBER_BOOLEAN:
      return GetValue<bool>(info) ? 1.0 : 0.0;
    case TunableType::INT32:
    case TunableType::MEMBER_INT32:
      return static_cast<double>(GetValue<int32_t>(info));
    case TunableType::INT64:
    case TunableType::MEMBER_INT64:
      return static_cast<double>(GetValue<int64_t>(info));
    case TunableType::FLOAT:
    case TunableType::MEMBER_FLOAT:
      return static_cast<double>(GetValue<float>(info));
    case TunableType::DOUBLE:
    case TunableType::MEMBER_DOUBLE:
      return GetValue<double>(info);
    case TunableType::STRING:
    case TunableType::MEMBER_STRING:
      return GetValue<std::string>(info);
    default:
      return std::nullopt;
  }
}

void WriteTunable(const TunableInfo& info, const TunableValue& value) {
  if (IsString(info.type)) {
    SetValue<std::string>(info, std::get<std::string>(value));
    return;
  }
  const double number = std::get<double>(value);
  switch (info.type) {
    case TunableType::BOOLEAN:
    case TunableType::MEMBER_BOOLEAN:
      SetValue<bool>(info, number != 0);
      break;
    case TunableType::INT32:
    case TunableType::MEMBER_INT32:
      SetValue<int32_t>(info, static_cast<int32_t>(number));
      break;
    case TunableType::INT64:
    case TunableType::MEMBER_INT64:
      SetValue<int64_t>(info, static_cast<int64_t>(number));
      break;
    case TunableType::FLOAT:
    case TunableType::MEMBER_FLOAT:
      SetValue<float>(info, static_cast<float>(number));
      break;
    default:
      SetValue<double>(info, number);
      break;
  }
}

// Logs with timestamp 0, meaning "now", which a LoopTimestampedTelemetryBackend swaps for the loop
// timestamp.
void LogTunable(
  wpi::telemetry::TelemetryEntry& entry, TunableType type, const TunableValue& value) {
  if (IsString(type)) {
    entry.LogString(std::get<std::string>(value), "string", 0);
    return;
  }
  const double number = std::get<double>(value);
  switch (type) {
    case TunableType::BOOLEAN:
    case TunableType::MEMBER_BOOLEAN:
      entry.LogBoolean(number != 0, 0);
      break;
    case TunableType::INT32:
    case TunableType::MEMBER_INT32:
    case TunableType::INT64:
    case TunableType::MEMBER_INT64:
      entry.LogInt64(static_cast<int64_t>(number), 0);
      break;
    case TunableType::FLOAT:
    case TunableType::MEMBER_FLOAT:
      entry.LogFloat(static_cast<float>(number), 0);
      break;
    default:
      entry.LogDouble(number, 0);
      break;
  }
}

// What the input log file holds for a tunable on the current recorded loop. Empty if it holds
// nothing for it.
std::optional<TunableValue> ReadRecordedValue(std::string_view path, TunableType type) {
  // Tunable paths start with a slash, eg /Elevator/tunable/kP. Replay reads by log path and name.
  if (path.starts_with('/')) {
    path.remove_prefix(1);
  }
  const size_t slash = path.find_last_of('/');
  const std::string_view logPath = slash == std::string_view::npos ? "" : path.substr(0, slash);
  const std::string_view name = slash == std::string_view::npos ? path : path.substr(slash + 1);

  if (IsString(type)) {
    if (std::optional<std::string> recorded = replay::ReadStringField(logPath, name)) {
      return std::move(*recorded);
    }
    return std::nullopt;
  }
  return replay::ReadNumberField(logPath, name);
}

// Does what WPILib's NetworkTables backend does after a tune.
void NotifyTuned(uint32_t uid, const TunableInfo& info) {
  wpi::tunables::TunableRegistry::ResetChangedAfterUpdate(uid);
  if (info.config && info.config->onTune) {
    wpi::tunables::TunableRegistry::RunAfterUpdate([uid] {
      const TunableInfo current = wpi::tunables::TunableRegistry::GetTunable(uid);
      if (current && current.config && current.config->onTune) {
        current.config->onTune(*current.tunable, current.config->parent);
      }
    });
  }
}

}  // namespace

LoggedTunableBackend::LoggedTunableBackend(
  std::shared_ptr<wpi::tunables::TunableBackend> networkTables,
  std::shared_ptr<wpi::telemetry::TelemetryBackend> logFile)
  : _networkTables(std::move(networkTables)), _logFile(std::move(logFile)) {}

template <typename Matches>
void LoggedTunableBackend::Forget(Matches matches) {
  std::erase_if(_tunables, [&](const LoggedTunable& tunable) {
    if (!matches(tunable)) {
      return false;
    }
    _logFile->RemoveEntry(tunable.path);
    return true;
  });
}

bool LoggedTunableBackend::Publish(std::string_view path, uint32_t uid,
  wpi::tunables::detail::TunableBase& tunable, const wpi::tunables::TunableConfig* config,
  TunableType type) {
  if (!_networkTables->Publish(path, uid, tunable, config, type)) {
    return false;
  }
  const TunableInfo info{&tunable, config, type};
  const std::optional<TunableValue> value = ReadTunable(info);
  if (!value) {
    return true;
  }
  std::shared_ptr<wpi::telemetry::TelemetryEntry> entry = _logFile->GetEntry(path);
  // Carries a unit tunable's unit, as telemetry does.
  if (config && config->properties.is_object()) {
    for (const auto& [key, property] : config->properties.get_object()) {
      entry->SetProperty(key, property.to_string());
    }
  }
  // Logs its starting value, so replay starts from it too, even if the code's default has changed.
  LogTunable(*entry, type, *value);
  _tunables.push_back({std::string(path), uid, std::move(entry), std::nullopt});
  return true;
}

void LoggedTunableBackend::MarkDirty(uint32_t uid) {
  _networkTables->MarkDirty(uid);
}

void LoggedTunableBackend::Remove(std::string_view path) {
  _networkTables->Remove(path);
  Forget([&](const LoggedTunable& tunable) { return tunable.path == path; });
}

std::vector<LoggedTunableBackend::PublishedTunable> LoggedTunableBackend::RemovePrefix(
  std::string_view prefix) {
  std::vector<PublishedTunable> removed = _networkTables->RemovePrefix(prefix);
  for (const PublishedTunable& published : removed) {
    Forget([&](const LoggedTunable& tunable) { return tunable.path == published.path; });
  }
  return removed;
}

void LoggedTunableBackend::UnregisterTunable(uint32_t uid) {
  _networkTables->UnregisterTunable(uid);
  Forget([&](const LoggedTunable& tunable) { return tunable.uid == uid; });
}

void LoggedTunableBackend::Retire() {
  _networkTables->Retire();
  Forget([](const LoggedTunable&) { return true; });
}

void LoggedTunableBackend::Update() {
  if (replay::IsActive()) {
    UpdateFromInputLogFile();
  } else {
    UpdateFromNetworkTables();
  }
}

void LoggedTunableBackend::UpdateFromNetworkTables() {
  // NetworkTables' Update() is the only place a tune lands, so whatever it changes was tuned.
  std::vector<std::optional<TunableValue>> before;
  before.reserve(_tunables.size());
  for (const LoggedTunable& tunable : _tunables) {
    before.push_back(ReadTunable(wpi::tunables::TunableRegistry::GetTunable(tunable.uid)));
  }

  _networkTables->Update();

  // WPILib holds back tune callbacks, which may publish or remove tunables, until every backend has
  // updated. So _tunables can't change during Update(), and before[i] still matches _tunables[i].
  for (size_t i = 0; i < _tunables.size(); ++i) {
    const TunableInfo info = wpi::tunables::TunableRegistry::GetTunable(_tunables[i].uid);
    const std::optional<TunableValue> after = ReadTunable(info);
    if (after && after != before[i]) {
      LogTunable(*_tunables[i].entry, info.type, *after);
    }
  }
}

void LoggedTunableBackend::UpdateFromInputLogFile() {
  for (LoggedTunable& tunable : _tunables) {
    const TunableInfo info = wpi::tunables::TunableRegistry::GetTunable(tunable.uid);
    if (!info) {
      continue;
    }
    // A recorded value only changes on a tune, so this skips loops where nothing was tuned.
    std::optional<TunableValue> recorded = ReadRecordedValue(tunable.path, info.type);
    if (!recorded || recorded == tunable.recorded) {
      continue;
    }
    tunable.recorded = std::move(recorded);
    WriteTunable(info, *tunable.recorded);
    LogTunable(*tunable.entry, info.type, *tunable.recorded);
    NotifyTuned(tunable.uid, info);
  }
}

}  // namespace logging::backends
