#pragma once

#include <cstddef>
#include <span>
#include <string>

#include "talOS/launcher/hardware_record.h"

namespace talos::launcher::detail {

// Decodes one recorded Packet payload (sizeof(hardware::Packet) bytes) into
// `out`. Empty on success, else why it does not decode: a payload of the wrong
// size, a Packet size past its buffer, or bytes the codec rejects. Reads only
// inside `payload`; never throws.
std::string DecodeHardwareRecord(HardwareRecord kind,
                                 std::span<const std::byte> payload,
                                 HardwarePacket& out);

}  // namespace talos::launcher::detail
