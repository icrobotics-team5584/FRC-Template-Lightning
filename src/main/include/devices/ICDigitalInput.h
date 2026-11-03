// A digital input on a DIO port, eg a button, limit switch or beam break.
#pragma once

#include <wpi/hardware/discrete/DigitalInput.hpp>

#include <string_view>

#include "devices/Device.h"
#include "devices/DigitalInputReport.h"

namespace devices {

class ICDigitalInput : public Device {
 public:
  // Create a digital input on a DIO channel.
  // Throws if another digital input or output already uses this channel.
  ICDigitalInput(std::string_view logPath, int channel);

  // Gets the level on the wire: true is high. Many buttons and beam breaks read low (false) when
  // they are pressed or broken.
  bool Get() const;

  // Sets the level the simulated input reads on the next loop.
  void IterateSim(bool value);

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;

  wpi::DigitalInput _input;

  DigitalInputReport _report{};
};

}  // namespace devices
