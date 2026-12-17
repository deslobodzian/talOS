#pragma once

// The ring of each simulation truth topic that is not the default MAX_SLOTS,
// stated once for its writer and its readers (and the --describe of each,
// from which the launcher creates the segment).

#include <cstddef>

namespace talos::hardware::sim {

// /sim/telemetry/pieces (sim.GamePieces, 14232 B): its one reader takes only
// the newest message, so a ring need only outlast one read. At 23.3 Hz, its
// fastest rate, eight slots take 343 ms to lap, against a copy of
// microseconds; 1024 would hold 14.6 MB for nothing (REQ-DEV-43).
inline constexpr std::size_t kPiecesSlots = 8;

}  // namespace talos::hardware::sim
