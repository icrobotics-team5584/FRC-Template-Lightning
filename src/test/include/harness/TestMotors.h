// Motor factories shared by parameterised tests of the vendor-neutral interface.

#pragma once

#include <array>
#include <memory>
#include <string_view>

namespace devices {
class ICMotor;
}

namespace testMotors {

std::unique_ptr<devices::ICMotor> MakeKraken(std::string_view logPath, int canId);
std::unique_ptr<devices::ICMotor> MakeVortex(std::string_view logPath, int canId);
std::unique_ptr<devices::ICMotor> MakeNeo(std::string_view logPath, int canId);

struct Vendor {
  const char* name;
  std::unique_ptr<devices::ICMotor> (*makeMotor)(std::string_view logPath, int canId);
};

inline constexpr std::array<Vendor, 3> VENDORS{{
  {"Kraken", &MakeKraken},
  {"Vortex", &MakeVortex},
  {"Neo", &MakeNeo},
}};

}  // namespace testMotors
