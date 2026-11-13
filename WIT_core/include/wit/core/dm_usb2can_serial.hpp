#pragma once

#include "wit/core/wit_usb2can_serial.hpp"

namespace wit::core {

// Both current arms use the same classic Damiao USB2CAN serial framing.
// Keep the historical WIT name available while exposing the actual adapter
// family for new multi-vendor configuration.
using DmUsb2CanClassicTransport = WitUsb2CanSerialTransport;

}  // namespace wit::core
