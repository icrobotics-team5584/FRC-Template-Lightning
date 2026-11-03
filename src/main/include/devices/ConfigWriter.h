// Writes a device's config on a separate thread, retrying until it lands.
// Each motor owns one ConfigWriter. One worker thread shared by every ConfigWriter runs their
// writes in a round robin.
#pragma once

#include <wpi/units/time.hpp>
#include <wpi/util/Alert.hpp>

#include <functional>
#include <string>
#include <string_view>

namespace devices {

class ConfigWriter {
 public:
  explicit ConfigWriter(std::string_view logPath);
  // Drops a pending write, and waits for one already running to finish.
  ~ConfigWriter();

  ConfigWriter(const ConfigWriter&) = delete;
  ConfigWriter& operator=(const ConfigWriter&) = delete;
  ConfigWriter(ConfigWriter&&) = delete;
  ConfigWriter& operator=(ConfigWriter&&) = delete;

  /**
   * Queue a config to be written to a device. The write runs on a worker thread, and is retried
   * every 20 ms until it lands or until a newer queued write replaces it.
   * Returns immediately.
   *
   * @param write a function to apply the config, taking as input whether to reset the device's
   * settings to defaults first and returning whether the write succeeded. The function must be
   * thread safe.
   * @param resetFirst Set to reset the device's settings to defaults before writing this config.
   */
  void Queue(std::function<bool(bool reset)> write, bool resetFirst = false);

  // Logs configPending and configFailedAttempts, and raises configNotApplied after 3 failed
  // attempts in a row. Call once per loop.
  void UpdateLogs();

  // Waits until this writer's queued write has landed. Returns false if that takes longer than
  // timeout. A write that doesn't land in time keeps retrying in the background.
  bool WaitUntilLanded(wpi::units::second_t timeout);

  // Waits until every ConfigWriter's writes have landed. Returns false if that takes longer than
  // timeout.
  static bool WaitUntilAllLanded(wpi::units::second_t timeout);

 private:
  friend class ConfigWorker;

  std::string _logPath;

  // Guarded by the worker's mutex.
  std::function<bool(bool reset)> _pending;
  bool _isWriting = false;
  bool _resetRequested = false;
  int _failedAttempts = 0;

  wpi::util::Alert _notAppliedAlert;
};

}  // namespace devices
