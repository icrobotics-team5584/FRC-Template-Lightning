#include "utilities/logging/Backends.h"

#include "utilities/logging/LoggedTunableBackend.h"
#include "utilities/logging/LoopTimestampedTelemetryBackend.h"

#include <wpi/backend/DataLogTelemetryBackend.hpp>
#include <wpi/backend/NetworkTablesTelemetryBackend.hpp>
#include <wpi/backend/NetworkTablesTunableBackend.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/telemetry/MultiTelemetryBackend.hpp>
#include <wpi/telemetry/TelemetryRegistry.hpp>
#include <wpi/tunables/TunableRegistry.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace logging::backends {

void Register(wpi::log::DataLog& logFile) {
  wpi::nt::NetworkTableInstance networkTables = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string networkTablesRoot = "/" + std::string(TELEMETRY_ROOT);

  std::vector<std::shared_ptr<wpi::telemetry::TelemetryBackend>> backends{
    std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(networkTables, networkTablesRoot),
    std::make_shared<wpi::backend::DataLogTelemetryBackend>(logFile, TELEMETRY_ROOT),
  };
  wpi::telemetry::TelemetryRegistry::RegisterBackend(
    "", std::make_shared<LoopTimestampedTelemetryBackend>(
          std::make_shared<wpi::telemetry::MultiTelemetryBackend>(std::move(backends))));

  // Tunables log to a separate log file backend from the one above, so a tunable doesn't also land
  // in NetworkTables as telemetry. NetworkTables already has it as a tunable.
  wpi::tunables::TunableRegistry::RegisterBackend("",
    std::make_shared<LoggedTunableBackend>(
      std::make_shared<wpi::backend::NetworkTablesTunableBackend>(networkTables, networkTablesRoot),
      std::make_shared<LoopTimestampedTelemetryBackend>(
        std::make_shared<wpi::backend::DataLogTelemetryBackend>(logFile, TELEMETRY_ROOT))));
}

}  // namespace logging::backends
