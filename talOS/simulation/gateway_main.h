#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/manifest.h"
#include "talOS/events/time.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/schedules.h"

// The lightweight simulator's program (README.md): flag parsing, --describe,
// the robot config applied to the physics backend, the UDP endpoint, the
// registry row and the wall-clock loop. `sim_gateway` runs it as is. A
// program that calls RunSimGateway with an extension can configure the
// physics backend before the first Reconfigure, run before and after each
// tick, stamp the Driver Station packets and declare topics of its own.
namespace talos::simulation {

// What BeforeTick sees of the tick about to run.
struct TickInput {
  uint64_t now_us{};                    // this tick's node-clock time
  std::optional<uint64_t> schedule_us;  // since the schedules' time zero
  // The Driver Station data the tick uses: its flags enable the gateway, and
  // it goes out in this tick's packet if one is due, stamped then with its
  // mode generation (driver_station::Sampler). Valid during the call.
  const driver_station::DriverStationData* driver_station{};
  // --push-schedule's load on the chassis this tick, zero while none is due.
  PlanarWrench push;
};

// The FMS fields a Driver Station packet carries that only an extension sets.
// The gateway keeps one FmsStamp for the whole run, all zero until the first
// Stamp writes it; every tick, after Endpoint::Tick, it calls Stamp and
// copies the stamp into the Driver Station data, so a packet carries the
// stamp as of the tick it is sent on. Without an extension the packets carry
// match_time_s 0 and an empty game_specific_message. The message ends at its
// first NUL and at most at kMaxGameMessageLength - 1 characters (the codec's
// limit). A non-finite match_time_s goes out as 0.
struct FmsStamp {
  float match_time_s{0.0f};
  std::array<char, driver_station::kMaxGameMessageLength>
      game_specific_message{};
};

// One of the extension's own topics, as the registry row reports it (the
// gateway reports /sim/state's the same way): messages written, writes that
// failed, the last write's sequence and node-clock time in ns.
struct TopicCount {
  uint64_t samples{}, dropped{}, sequence{};
  int64_t last_ns{};
};

// Every hook runs on the gateway's only thread. A hook's std::exception ends
// the program with exit 1 and its message on stderr, without the summary. A
// program with an extension always runs the physics backend, as if --physics
// were given. Anything the extension attaches to the backend (an external
// plant) must outlive RunSimGateway.
class GatewayExtension {
 public:
  virtual ~GatewayExtension() = default;
  // Domain-randomization perturbations from CLI flags (REQ-DEV-53). Called
  // before Configure with the effective perturbations (identity when no
  // perturbation flags were supplied). Throw: exit 1.
  virtual void SetPerturbations(
      const hardware::sim::PlantPerturbations& /*perturbations*/) {}
  // Whether BeforeTick applies TickInput::push. The gateway refuses
  // --push-schedule otherwise, so a push is never silently ignored.
  virtual bool SupportsPush() const { return false; }
  // Output path from `--sim-scene-out` for exporting a scene descriptor JSON
  // (REQ-DEV-56). Called before Configure only when `--sim-scene-out` is set.
  // Throw: exit 1.
  virtual void SetSimSceneOut(std::string_view /*path*/) {}
  // After [simulation] is applied to `backend`, before Reconfigure; throw
  // std::invalid_argument to refuse (exit 1 with the message).
  virtual void Configure(const config::RobotConfig& config,
                         const hardware::sim::PhysicsOptions& options,
                         hardware::sim::PhysicsSimBackend& backend) = 0;
  // Every tick, after the Driver Station data is stamped with the tick's mode
  // and before Endpoint::Tick (which reads the backend and so steps a
  // physics plant), whether or not a Driver Station packet is due this tick.
  // `schedule_us` is set once the schedules' time zero (the loop's start, or
  // --schedule-start-file's time) is known and reached. Throw: exit 1.
  virtual void BeforeTick(const TickInput& tick) {}
  // Every tick, after Endpoint::Tick and before the tick's Driver Station
  // packet (if one is due) is encoded, whether or not one is: `fms` is the
  // run's one stamp (FmsStamp), which the extension may rewrite; the packet
  // carries it as of this tick. Throw: exit 1.
  virtual void Stamp(FmsStamp& fms) {}
  virtual void AfterTick(uint64_t now_us) = 0;  // throw: exit 1
  // The topics the extension publishes itself (SENDER entries; the gateway
  // does not open them; ids are renumbered after the gateway's own). Called
  // once per program, before Configure, for --describe's manifest as well as
  // the registry row, so it must not depend on the config or Configure: the
  // launcher refuses a run whose endpoints differ from its --describe probe.
  // --describe calls no other hook. The program exits 1, --describe included,
  // when an entry's name is empty, exceeds event::MAX_SOURCE_NAME, repeats
  // /sim/state's, /sim/state/chassis's or another entry's, has a kind other
  // than SENDER, or when the gateway's topics and the entries exceed a
  // registry row's introspect::kMaxSourcesPerNode (64), so at most 62 entries.
  // Throw: exit 1.
  virtual event::Manifest Topics() const { return {}; }
  // The ring, in slots, of Topics()' entry `index`, which --describe
  // declares and the extension's own publisher must open: a power of two in
  // [2, MAX_SLOTS], or 0 for MAX_SLOTS, every other topic's. Called with
  // Topics(), once per entry; a ring out of range exits 1.
  virtual uint32_t TopicSlots(std::size_t /*index*/) const { return 0; }
  // After AfterTick, once per tick while the registry row is up: one entry
  // per Topics() entry, in its order, zeroed before the call. Throw: exit 1.
  virtual void Counts(std::span<TopicCount> out) const {}
  // Only on a normal end (the stop signal or --duration-s), after the
  // outputs are neutralised and the summary line is printed; not after a
  // hook or the loop has thrown. Appends to the stdout summary.
  virtual void Finish() = 0;
};

// Where the physics backend starts the robot: `flag` (the `--start-pose`
// given) when set, else the config's `[simulation.start_pose]`, else
// config::SimulationStartPose's defaults (2, 2, 0). Writes it into
// `options` and returns where it came from, "--start-pose", "config" or
// "default", which the gateway prints on its backend line.
std::string_view ApplyStartPose(
    const config::RobotConfig& config,
    const std::optional<config::SimulationStartPose>& flag,
    hardware::sim::PhysicsOptions& options);

struct GatewayProgramInfo {
  std::string_view target;        // --describe and registry target
  std::string_view backend_name;  // stderr "backend=" for the physics backend
  bool physics_only{false};       // --physics implied and accepted
                                  // (an extension implies it too)
};

// Next loop deadline on the node clock after a tick starting at `tick_start`
// finishes at `end`, with `deadline` the previous deadline and `period` the
// configured tick period (REQ-RT-06, REQ-RT-07).
// - While each tick finishes on time (`deadline + period > end`), advancing by
//   `period` preserves exact periodic phase.
// - After a host pause or tick overrun (`deadline + period <= end`), missed
//   deadlines are dropped and the next tick schedules at
//   `max(end, tick_start + period)`: a host pause with fast tick work still
//   waits a full `period` from `tick_start` (preventing zero-sleep UDP
//   catch-up bursts), whereas a slow tick whose work already exceeded `period`
//   resumes immediately at `end` without forcing an extra idle `period` sleep
//   or latching into a 2x-substep overrun spiral.
constexpr event::MonotonicTime NextTickDeadline(event::MonotonicTime deadline,
                                                event::MonotonicTime tick_start,
                                                event::MonotonicTime end,
                                                event::Duration period) {
  const auto next = deadline + period;
  if (next > end) return next;
  const auto min_next = tick_start + period;
  return end > min_next ? end : min_next;
}

// The gateway's whole program; returns main's exit code. `extension` may be
// null. A hook's exception exits 1 with its message on stderr, as every other
// error does.
int RunSimGateway(int argc, char** argv, const GatewayProgramInfo& program,
                  GatewayExtension* extension);

}  // namespace talos::simulation
