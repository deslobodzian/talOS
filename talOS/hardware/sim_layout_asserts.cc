// Compile-time checks of the simulation truth messages declared in sim.fbs:
// building this file is the check, so a layout change fails the build
// (REQ-DEV-35). Each field's offset is pinned by the telemetry
// channel model's test (talOS/telemetry/tests/channels_test.cc).

#include "sim/sim_generated.h"
#include "talOS/node/node.h"

namespace talos::hardware {

// REQ-DEV-40: /sim/state/match's shared-memory slot contract.
static_assert(
    sizeof(sim::MatchState) == 40,
    "sim.MatchState size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(sim::MatchState) == 8,
    "sim.MatchState alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(Message<sim::MatchState>);

// REQ-DEV-43: /sim/telemetry/pieces's shared-memory slot contract.
static_assert(
    sizeof(sim::PieceClass) == 16,
    "sim.PieceClass size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(sim::PieceClass) == 4,
    "sim.PieceClass alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(
    sizeof(sim::GamePieces) == 14232,
    "sim.GamePieces size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(sim::GamePieces) == 8,
    "sim.GamePieces alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(Message<sim::GamePieces>);

// REQ-DEV-53, REQ-DEV-54: /sim/state/chassis's shared-memory slot contract.
static_assert(
    sizeof(sim::ChassisPose) == 104,
    "sim.ChassisPose size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(sim::ChassisPose) == 8,
    "sim.ChassisPose alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(Message<sim::ChassisPose>);

// REQ-DEV-54: /sim/state/vision's shared-memory slot contract.
static_assert(
    sizeof(sim::VisionVisibility) == 112,
    "sim.VisionVisibility size changed; update tools/data_flow_sizes_test.cc");
static_assert(alignof(sim::VisionVisibility) == 8,
              "sim.VisionVisibility alignment changed; update "
              "tools/data_flow_sizes_test.cc");
static_assert(Message<sim::VisionVisibility>);

// REQ-DEV-53: /sim/state/wheels's shared-memory slot contract.
static_assert(
    sizeof(sim::WheelContacts) == 144,
    "sim.WheelContacts size changed; update tools/data_flow_sizes_test.cc");
static_assert(alignof(sim::WheelContacts) == 8,
              "sim.WheelContacts alignment changed; update "
              "tools/data_flow_sizes_test.cc");
static_assert(Message<sim::WheelContacts>);

}  // namespace talos::hardware
