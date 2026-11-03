#include "devices/ConfigWriter.h"

#include <wpi/telemetry/Telemetry.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

namespace devices {

namespace {

constexpr std::chrono::milliseconds RETRY_PERIOD{20};
constexpr int FAILED_ATTEMPTS_BEFORE_ALERT = 3;

}  // namespace

// The one thread that runs every ConfigWriter's writes. A single thread is enough for every device,
// because a healthy write is a single CAN round trip.
class ConfigWorker {
 public:
  static ConfigWorker& GetInstance() {
    static ConfigWorker worker;
    return worker;
  }

  ~ConfigWorker() {
    {
      std::scoped_lock lock{_mutex};
      _stopping = true;
    }
    _changed.notify_all();
    _thread.join();
  }

  std::mutex _mutex;
  // Notified when a write is queued or finishes, and when stopping.
  std::condition_variable _changed;
  std::vector<ConfigWriter*> _writers;

 private:
  ConfigWorker() : _thread([this] { Run(); }) {}

  bool IsRegistered(const ConfigWriter* writer) const {
    return std::find(_writers.begin(), _writers.end(), writer) != _writers.end();
  }

  // Tries each pending write once per pass, so a device that isn't answering only costs the others
  // one attempt each pass.
  void Run() {
    std::unique_lock lock{_mutex};
    while (!_stopping) {
      std::vector<ConfigWriter*> pending;
      for (ConfigWriter* writer : _writers) {
        if (writer->_pending) {
          pending.push_back(writer);
        }
      }
      if (pending.empty()) {
        _changed.wait(lock);
        continue;
      }

      bool anyFailed = false;
      for (ConfigWriter* writer : pending) {
        // The lock is dropped while writing, so this writer may have been destroyed since.
        if (!IsRegistered(writer) || !writer->_pending) {
          continue;
        }
        std::function<bool(bool)> write = std::move(writer->_pending);
        writer->_pending = nullptr;
        writer->_isWriting = true;
        // The reset flag is read and cleared together with the write, under the same lock. A reset
        // requested after this point then goes with a later write, not this one.
        const bool reset = writer->_resetRequested;
        writer->_resetRequested = false;

        lock.unlock();
        bool landed = false;
        try {
          landed = write(reset);
        } catch (...) {
          // An exception escaping this thread would end the program. Counting it as a failed
          // attempt raises the device's alert instead.
        }
        lock.lock();

        writer->_isWriting = false;
        if (landed) {
          writer->_failedAttempts = 0;
        } else {
          writer->_failedAttempts++;
          anyFailed = true;
          if (reset) {
            writer->_resetRequested = true;
          }
          // A newer write replaces this one rather than queuing behind it.
          if (!writer->_pending) {
            writer->_pending = std::move(write);
          }
        }
        _changed.notify_all();
      }

      if (anyFailed) {
        _changed.wait_for(lock, RETRY_PERIOD, [this] { return _stopping; });
      }
    }
  }

  bool _stopping = false;
  // Declared last, so it starts once everything it uses is built.
  std::thread _thread;
};

ConfigWriter::ConfigWriter(std::string_view logPath)
  : _logPath(logPath),
    _notAppliedAlert(_logPath + "/configNotApplied",
      _logPath + ": config writes are failing. The device may be running an older config.",
      wpi::util::Alert::Level::HIGH) {
  ConfigWorker& worker = ConfigWorker::GetInstance();
  std::scoped_lock lock{worker._mutex};
  worker._writers.push_back(this);
}

ConfigWriter::~ConfigWriter() {
  ConfigWorker& worker = ConfigWorker::GetInstance();
  std::unique_lock lock{worker._mutex};
  std::erase(worker._writers, this);
  // The running write may use the device this belongs to, which is destroyed next.
  worker._changed.wait(lock, [this] { return !_isWriting; });
}

void ConfigWriter::Queue(std::function<bool(bool reset)> write, bool resetFirst) {
  ConfigWorker& worker = ConfigWorker::GetInstance();
  {
    std::scoped_lock lock{worker._mutex};
    _pending = std::move(write);
    _resetRequested = _resetRequested || resetFirst;
  }
  worker._changed.notify_all();
}

void ConfigWriter::UpdateLogs() {
  bool isPending = false;
  int failedAttempts = 0;
  {
    ConfigWorker& worker = ConfigWorker::GetInstance();
    std::scoped_lock lock{worker._mutex};
    isPending = _pending || _isWriting;
    failedAttempts = _failedAttempts;
  }
  wpi::telemetry::TelemetryTable& table = wpi::telemetry::GetTable(_logPath);
  table.Log("configPending", isPending);
  table.Log("configFailedAttempts", failedAttempts);
  _notAppliedAlert.Set(failedAttempts >= FAILED_ATTEMPTS_BEFORE_ALERT);
}

bool ConfigWriter::WaitUntilLanded(wpi::units::second_t timeout) {
  ConfigWorker& worker = ConfigWorker::GetInstance();
  std::unique_lock lock{worker._mutex};
  // A failed write puts itself back in _pending, so this keeps waiting through retries.
  return worker._changed.wait_for(lock, std::chrono::duration<double>{timeout.value()},
    [this] { return !_pending && !_isWriting; });
}

bool ConfigWriter::WaitUntilAllLanded(wpi::units::second_t timeout) {
  ConfigWorker& worker = ConfigWorker::GetInstance();
  std::unique_lock lock{worker._mutex};
  return worker._changed.wait_for(lock, std::chrono::duration<double>{timeout.value()}, [&worker] {
    return std::none_of(worker._writers.begin(), worker._writers.end(),
      [](const ConfigWriter* writer) { return writer->_pending || writer->_isWriting; });
  });
}

}  // namespace devices
