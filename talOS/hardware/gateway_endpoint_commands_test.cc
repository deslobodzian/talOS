// Command-draining, framing, error-surfacing, and state-cadence tests for the
// gateway's UDP endpoint (linked alongside gateway_endpoint_test.cc in the
// integration-lane gateway_endpoint_test target).

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "config_wire.h"
#include "endpoint.h"
#include "gateway.h"
#include "gateway_endpoint_test_support.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "sim_backend.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/types.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware {
namespace {

using namespace endpoint_test;  // NOLINT(google-build-using-namespace)
using namespace gateway_test;   // NOLINT(google-build-using-namespace)

// After a stall the socket holds a command backlog; replaying it would put
// every superseded demand on the CAN bus back-to-back.
// REQ-SAFE-17: only the newest command a tick drains is applied.
TEST(Endpoint, AppliesOnlyTheNewestQueuedCommand) {
  EndpointRig rig{3012};
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  rig.gateway.Tick(1000, true);
  // Every frame sent is queued before the next Tick, so that Tick drains
  // the whole backlog.
  ASSERT_TRUE(rig.ConnectSynchronous());
  auto command = Request(rig.gateway);
  const auto send = [&](uint64_t sequence, double demand) {
    command.motors[0].demand = demand;
    SendCommand(rig.companion, command, 1000, protocol::kFlagNone, sequence);
  };
  // Each command's demand is its sequence, so the applied demand names the
  // command it came from.
  for (uint64_t sequence = 1; sequence <= 5; ++sequence) {
    send(sequence, static_cast<double>(sequence));
  }
  ASSERT_FALSE(HasFailure());
  uint64_t received = rig.endpoint.udp_stats().received_frames;
  int applied = rig.backend.applied;
  ASSERT_EQ(rig.endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
  ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 5u);
  EXPECT_EQ(rig.backend.applied - applied, 1);
  EXPECT_EQ(rig.gateway.snapshot().last_command_sequence, 5u);
  ASSERT_FALSE(rig.backend.last_requests.empty());
  EXPECT_DOUBLE_EQ(rig.backend.last_requests[0].demand, 5.0);
  EXPECT_EQ(rig.gateway.snapshot().counters.rejected_command_count, 0u);

  // Arrival order is not sequence order: of a tick's commands the highest
  // sequence is applied, not the last received. The pair is sent higher
  // first: the lower one drained with it must not replace it.
  send(7, 0.07);
  send(6, 0.06);
  ASSERT_FALSE(HasFailure());
  received = rig.endpoint.udp_stats().received_frames;
  applied = rig.backend.applied;
  ASSERT_EQ(rig.endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
  ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 2u);
  EXPECT_EQ(rig.backend.applied - applied, 1);
  EXPECT_EQ(rig.gateway.snapshot().last_command_sequence, 7u);
  ASSERT_FALSE(rig.backend.last_requests.empty());
  EXPECT_DOUBLE_EQ(rig.backend.last_requests[0].demand, 0.07);
  EXPECT_EQ(rig.gateway.snapshot().counters.rejected_command_count, 0u);
}

// A command frame the gateway refuses on identity (another boot,
// configuration, epoch or manifest size, an observation of a State it never
// published, or one already older than the command timeout) changes neither
// which command of its tick is applied, whatever its sequence, nor whether
// any later command is; one that passes identity but fails structure (a
// motor or output the configuration does not have) displaces every older
// command of its tick. Differential, over generated batches: one gateway
// drains each batch whole, a twin drains only the bridge's frames newer than
// every structure-refused one, and every output, sequence, epoch and
// acceptance must match; the refused frame the highest-sequence rule alone
// would pick is still counted, and so is the newest that passes identity.
// REQ-SAFE-17
TEST(Endpoint, RefusedCommandFramesChangeNoAppliedCommand) {
  using Link = EndpointRig<FakeBackend>;
  uint64_t now_us = 1000000;
  const auto make_link = [&] {
    auto link = std::make_unique<Link>(3016);
    EXPECT_TRUE(link->gateway.Reconfigure(SwerveConfig(true)));
    // Every frame of a batch is queued before the Tick that judges it.
    EXPECT_TRUE(link->ConnectSynchronous());
    EXPECT_EQ(link->endpoint.Tick(now_us, true), protocol::UdpStatus::kOk);
    return link;
  };
  const auto junk = make_link();
  const auto clean = make_link();
  ASSERT_FALSE(HasFailure());
  enum class Kind {
    kBridge,
    kIdentity,   // Refused on identity.
    kStructure,  // The bridge's identity; refused on structure.
  };
  struct Frame {
    uint64_t sequence;
    Command command;
    Kind kind;
  };
  std::mt19937_64 random{0x5ec3};  // Fixed: a failing batch reproduces.
  uint64_t next_sequence = 1;
  int judged = 0;
  for (int batch = 0; judged < 200 && batch < 400; ++batch) {
    now_us += 5000;
    const bool enabled = random() % 8 != 0;
    const auto valid = Request(clean->gateway);
    ASSERT_EQ(valid, Request(junk->gateway)) << "batch " << batch;
    const uint64_t timeout_us = clean->gateway.config().command_timeout_us;
    std::vector<Frame> frames;
    const int valid_count = static_cast<int>(random() % 4);
    const int structure_count = static_cast<int>(random() % 3);
    const int junk_count = static_cast<int>(random() % 4);
    // The bridge's and the structure-refused frames take consecutive
    // sequences in a random order, so either may be the newer.
    std::vector<Kind> kinds(static_cast<std::size_t>(valid_count),
                            Kind::kBridge);
    kinds.insert(kinds.end(), static_cast<std::size_t>(structure_count),
                 Kind::kStructure);
    std::shuffle(kinds.begin(), kinds.end(), random);
    uint64_t newest_structure = 0;
    for (int i = 0; i < static_cast<int>(kinds.size()); ++i) {
      Frame frame{next_sequence++, valid, kinds[static_cast<std::size_t>(i)]};
      auto& c = frame.command;
      if (frame.kind == Kind::kBridge) {
        c.motors[0].demand = 0.001 * (1 + ((batch * 4) + i) % 1000);
      } else {
        newest_structure = frame.sequence;
        c.motors[0].demand = -0.25;
        switch (random() % 3) {
          case 0:
            c.motors[0].id = 65535;
            break;
          case 1:
            c.motors[0].id = c.motors[1].id;
            break;
          default:
            c.digital_output_count = 1;
            c.digital_outputs[0] = {65535, true};
            break;
        }
      }
      frames.push_back(frame);
    }
    for (int i = 0; i < junk_count; ++i) {
      Frame frame{0, valid, Kind::kIdentity};
      auto& c = frame.command;
      c.motors[0].demand = -0.5;
      switch (random() % 7) {
        case 0:
          c.boot_id += 1 + random() % 1000;
          break;
        case 1:
          c.config_id ^= 1 + random() % 1000;
          break;
        case 2:
          // Past any epoch the tick itself can start (an enable edge).
          c.epoch += 1000 + random() % 1000;
          break;
        case 3:
          c.epoch = c.epoch > 0 ? c.epoch - 1 : c.epoch + 1;
          break;
        case 4:
          c.count = static_cast<uint16_t>(c.count - 1);
          break;
        case 5:
          // Newer than the State the tick publishes at now_us.
          c.observed_time_us = now_us + 1 + random() % 1000;
          break;
        default:
          c.observed_time_us = now_us - timeout_us;
          break;
      }
      switch (random() % 3) {
        case 0:
          frame.sequence = std::numeric_limits<uint64_t>::max();
          break;
        case 1:
          frame.sequence = next_sequence + random() % 1000;
          break;
        default:
          frame.sequence = random();
          break;
      }
      frames.push_back(frame);
    }
    std::shuffle(frames.begin(), frames.end(), random);
    // What the highest-sequence rule alone picks (the first received of
    // equal sequences): a refused frame it picks is still counted.
    const Frame* picked = nullptr;
    for (const auto& frame : frames) {
      if (picked == nullptr || frame.sequence > picked->sequence)
        picked = &frame;
    }
    const auto send = [&](Link& link, const Frame& frame) {
      SendCommand(link.companion, frame.command, now_us, protocol::kFlagNone,
                  frame.sequence);
    };
    const auto received = [](const Link& link) {
      return link.endpoint.udp_stats().received_frames;
    };
    const uint64_t junk_received = received(*junk);
    const uint64_t clean_received = received(*clean);
    const uint64_t junk_rejected =
        junk->gateway.snapshot().counters.rejected_command_count;
    const uint64_t clean_rejected =
        clean->gateway.snapshot().counters.rejected_command_count;
    // What the twin receives: the bridge's frames a structure-refused frame
    // of this batch has not displaced.
    const auto to_clean = [&](const Frame& frame) {
      return frame.kind == Kind::kBridge && frame.sequence > newest_structure;
    };
    const auto clean_count = static_cast<uint64_t>(
        std::count_if(frames.begin(), frames.end(), to_clean));
    for (const auto& frame : frames) {
      send(*junk, frame);
      if (to_clean(frame)) send(*clean, frame);
    }
    ASSERT_FALSE(HasFailure());
    EXPECT_EQ(junk->endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    EXPECT_EQ(clean->endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    for (Link* link : {junk.get(), clean.get()}) {
      protocol::DecodedFrame state;
      while (link->companion.TryReceive(&state) !=
             protocol::UdpStatus::kWouldBlock) {
      }
    }
    // Each Tick drained its whole batch: none is split across ticks.
    ASSERT_EQ(received(*junk) - junk_received, frames.size())
        << "batch " << batch;
    ASSERT_EQ(received(*clean) - clean_received, clean_count)
        << "batch " << batch;
    ++judged;
    EXPECT_EQ(junk->backend.applied, clean->backend.applied)
        << "batch " << batch;
    EXPECT_EQ(junk->backend.last_requests, clean->backend.last_requests)
        << "batch " << batch;
    const auto junk_state = junk->gateway.snapshot();
    const auto clean_state = clean->gateway.snapshot();
    EXPECT_EQ(junk_state.last_command_sequence,
              clean_state.last_command_sequence)
        << "batch " << batch;
    EXPECT_EQ(junk_state.epoch, clean_state.epoch) << "batch " << batch;
    EXPECT_EQ(junk_state.flags & kCommandActive,
              clean_state.flags & kCommandActive)
        << "batch " << batch;
    EXPECT_EQ(junk->endpoint.drained().accepted,
              clean->endpoint.drained().accepted)
        << "batch " << batch;
    // Every command here drives, so each one shown to Accept and refused is
    // counted: the frame the highest sequence picks when it fails the
    // identity check (refused on identity, or the bridge's own identity when
    // this tick began a new epoch), and then the newest that passes it, if
    // Accept refuses that one.
    const bool bridge_identity = valid.epoch == clean_state.epoch;
    const uint64_t clean_counted =
        clean_state.counters.rejected_command_count - clean_rejected;
    EXPECT_EQ(clean_counted,
              clean_count > 0 && !clean->endpoint.drained().accepted ? 1u : 0u)
        << "batch " << batch;
    const bool picked_fails_identity =
        picked != nullptr &&
        (picked->kind == Kind::kIdentity || !bridge_identity);
    const bool newest_refused = bridge_identity &&
                                valid_count + structure_count > 0 &&
                                !junk->endpoint.drained().accepted;
    const uint64_t junk_counted =
        (picked_fails_identity ? 1 : 0) + (newest_refused ? 1 : 0);
    EXPECT_EQ(junk_state.counters.rejected_command_count - junk_rejected,
              junk_counted)
        << "batch " << batch;
    if (HasFailure()) return;
  }
  EXPECT_EQ(judged, 200);
}

// The RoboRIO's latency line ages each drained command's observation on the
// RoboRIO's own clock, accepted and refused apart, so the endpoint reports
// the command a Tick handed the gateway (the newest it drained that passes
// the identity checks, else the newest it drained), what it observed and
// whether the gateway took it; a Tick that decoded none reports none.
// REQ-RT-25
TEST(Endpoint, ReportsTheCommandHandedToTheGatewayAndWhetherItWasAccepted) {
  EndpointRig<SimBackend> rig{3013};
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  // A command sent is queued before the next Tick, which drains it.
  ASSERT_TRUE(rig.ConnectSynchronous());
  ASSERT_EQ(rig.endpoint.Tick(5000, true), protocol::UdpStatus::kOk);
  EXPECT_FALSE(rig.endpoint.drained().present);
  auto command = Request(rig.gateway);
  ASSERT_EQ(command.observed_time_us, 5000u);
  const auto send = [&](uint64_t observed_time_us) {
    command.observed_time_us = observed_time_us;
    SendCommand(rig.companion, command, observed_time_us);
  };
  // Ticks at `now_us`; true when that Tick decoded a command.
  const auto drain = [&](uint64_t now_us, bool enabled) {
    EXPECT_EQ(rig.endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    return rig.endpoint.drained().present;
  };

  // Observed at 5000, drained by the tick at 10000 and taken.
  send(5000);
  ASSERT_TRUE(drain(10000, true));
  EXPECT_TRUE(rig.endpoint.drained().accepted);
  EXPECT_EQ(rig.endpoint.drained().observed_time_us, 5000u);
  EXPECT_EQ(rig.gateway.snapshot().last_command_sequence, 1u);
  // Nothing sent, nothing decoded.
  ASSERT_EQ(rig.endpoint.Tick(15000, true), protocol::UdpStatus::kOk);
  EXPECT_FALSE(rig.endpoint.drained().present);

  // Disabled, the gateway refuses it; the endpoint still reports it.
  send(15000);
  ASSERT_TRUE(drain(20000, false));
  EXPECT_FALSE(rig.endpoint.drained().accepted);
  EXPECT_EQ(rig.endpoint.drained().observed_time_us, 15000u);

  // Of a backlog drained by one tick, the newest is reported. Each command's
  // observation is 30000 plus its sequence, so the report names the command.
  ASSERT_EQ(rig.endpoint.Tick(40000, true), protocol::UdpStatus::kOk);
  command = Request(rig.gateway);
  for (int i = 0; i < 5; ++i) send(30000 + rig.companion.next_send_sequence());
  const uint64_t received = rig.endpoint.udp_stats().received_frames;
  ASSERT_TRUE(drain(40000, true));
  ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 5u);
  const auto sequence = rig.gateway.snapshot().last_command_sequence;
  EXPECT_EQ(sequence, rig.companion.next_send_sequence() - 1);
  EXPECT_TRUE(rig.endpoint.drained().accepted) << "sequence " << sequence;
  EXPECT_EQ(rig.endpoint.drained().observed_time_us, 30000 + sequence);
}

// A command frame whose payload does not decode (here one trailing byte) is a
// refused command: it counts in rejected_command_count, reaches no device
// and leaves the command in force to its own expiry.
// REQ-SAFE-17
TEST(Endpoint, CountsACommandWhosePayloadDoesNotDecode) {
  EndpointRig rig{3015};
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  rig.gateway.Tick(1000, true);
  ASSERT_TRUE(rig.Connect());
  const auto send = [&](const Command& command, bool trailing_byte) {
    std::array<uint8_t, kMaxCommandSize + 1> bytes{};
    auto size = Encode(command, std::span{bytes}.first(kMaxCommandSize));
    ASSERT_GT(size, 0u);
    if (trailing_byte) ++size;
    ASSERT_EQ(
        rig.companion.SendFrame(protocol::FrameType::kHardwareCommand,
                                protocol::kFlagNone, 1000, bytes.data(), size),
        protocol::UdpStatus::kOk);
  };
  // Ticks until the endpoint has received one more frame.
  const auto deliver = [&] {
    const uint64_t received = rig.endpoint.udp_stats().received_frames;
    return Eventually([&] {
      EXPECT_EQ(rig.endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
      return rig.endpoint.udp_stats().received_frames > received;
    });
  };
  const auto command = Request(rig.gateway);
  send(command, false);
  ASSERT_TRUE(deliver());
  ASSERT_TRUE(rig.endpoint.drained().accepted);
  const auto accepted = rig.gateway.snapshot();
  ASSERT_TRUE(accepted.flags & kCommandActive);
  const int applied = rig.backend.applied;

  send(command, true);
  ASSERT_TRUE(deliver());
  EXPECT_FALSE(rig.endpoint.drained().present);
  const auto state = rig.gateway.snapshot();
  EXPECT_EQ(state.counters.rejected_command_count,
            accepted.counters.rejected_command_count + 1);
  EXPECT_EQ(state.last_command_sequence, accepted.last_command_sequence);
  EXPECT_TRUE(state.flags & kCommandActive);
  EXPECT_EQ(rig.backend.applied, applied);
}

// Of one tick's command frames only the highest sequence is judged: an
// undecodable frame drained with a decoded command of a higher or equal
// sequence is superseded and not counted, one of a higher sequence is,
// whichever of the two arrived first; the decoded command is applied either
// way.
// REQ-SAFE-17
TEST(Endpoint, CountsAnUndecodableCommandWhateverItsArrivalOrder) {
  EndpointRig rig{3017};
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  rig.gateway.Tick(1000, true);
  // Both frames of a pair are queued before the Tick that judges them.
  ASSERT_TRUE(rig.ConnectSynchronous());
  const auto send = [&](uint64_t sequence, bool undecodable) {
    std::array<uint8_t, kMaxCommandSize + 1> bytes{};
    auto size =
        Encode(Request(rig.gateway), std::span{bytes}.first(kMaxCommandSize));
    EXPECT_GT(size, 0u);
    if (undecodable) ++size;  // One trailing byte: Decode refuses it.
    rig.companion.set_next_send_sequence(sequence);
    EXPECT_EQ(
        rig.companion.SendFrame(protocol::FrameType::kHardwareCommand,
                                protocol::kFlagNone, 1000, bytes.data(), size),
        protocol::UdpStatus::kOk);
  };
  uint64_t next = 10;
  for (const int offset : {-1, 0, 1}) {
    for (const bool undecodable_first : {true, false}) {
      SCOPED_TRACE(::testing::Message()
                   << "offset " << offset << ", undecodable first "
                   << undecodable_first);
      const uint64_t expected = offset > 0 ? 1 : 0;
      const uint64_t good = next;
      const uint64_t bad = good + offset;
      next += 3;
      const uint64_t received = rig.endpoint.udp_stats().received_frames;
      const uint64_t rejected =
          rig.gateway.snapshot().counters.rejected_command_count;
      if (undecodable_first) send(bad, true);
      send(good, false);
      if (!undecodable_first) send(bad, true);
      ASSERT_EQ(rig.endpoint.Tick(2000, true), protocol::UdpStatus::kOk);
      ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 2u);
      const auto state = rig.gateway.snapshot();
      EXPECT_EQ(state.counters.rejected_command_count - rejected, expected);
      EXPECT_EQ(state.last_command_sequence, good);
      EXPECT_TRUE(rig.endpoint.drained().accepted);
    }
  }
}

// Of one tick's commands, the newest that passes the identity checks is the
// tick's command even when Gateway::Accept then refuses its structure (a
// motor, digital output or PWM output that is not the configuration's): an
// older valid command drained with it was already replaced by the bridge, so
// it is never applied in its place, whichever arrived first. The refused one
// is counted once, nothing is applied, and the command in force before the
// tick keeps driving, its sequence the one the State echoes, until its own
// expiry. An older malformed command drained with a newer valid one is
// superseded: the valid one is applied and nothing is counted.
// REQ-SAFE-17
TEST(Endpoint, NewestCommandFailingStructureDisplacesAnOlderValidOne) {
  auto config = SwerveConfig(true);
  config.digital_outputs.push_back({40, "solenoid", 1});
  config.pwm_outputs.push_back({41, "servo", 0});
  EndpointRig rig{3018};
  ASSERT_TRUE(rig.gateway.Reconfigure(config));
  // Every frame sent is queued before the next Tick, which drains them all.
  ASSERT_TRUE(rig.ConnectSynchronous());
  uint64_t now_us = 1000;
  // Ticks `step_us` later and returns the State that tick sent.
  const auto tick = [&](uint64_t step_us = 1000) {
    now_us += step_us;
    return TickForState(rig.endpoint, rig.companion, now_us, true);
  };
  ASSERT_TRUE(tick());
  // A command the gateway takes, its first motor's demand naming it.
  const auto valid = [&](double demand) {
    auto c = Request(rig.gateway);
    c.motors[0].demand = demand;
    c.digital_output_count = 1;
    c.digital_outputs[0] = {40, false};
    c.pwm_output_count = 1;
    c.pwm_outputs[0] = {41, PwmMode::kOff, 0.0};
    return c;
  };
  const auto send = [&](uint64_t sequence, const Command& c) {
    SendCommand(rig.companion, c, now_us, protocol::kFlagNone, sequence);
  };
  constexpr double kPrior = 0.25, kGood = 0.5, kBad = 0.75;
  uint64_t next = 1;
  // Puts a fresh valid command in force: the one a refused command must not
  // stop.
  const auto apply_prior = [&] {
    const uint64_t prior = next++;
    send(prior, valid(kPrior));
    const auto state = tick();
    return state && state->last_command_sequence == prior;
  };
  // Every structure error Accept refuses in a command that decodes and passes
  // the identity checks (a bad slot or mode does not decode; a motor count is
  // identity).
  struct Malformation {
    const char* name;
    void (*apply)(Command&);
  };
  const std::array<Malformation, 6> malformations{{
      {"unknown motor id", [](Command& c) { c.motors[0].id = 65535; }},
      {"motor id out of order",
       [](Command& c) { c.motors[0].id = c.motors[1].id; }},
      {"digital output count", [](Command& c) { c.digital_output_count = 0; }},
      {"digital output id", [](Command& c) { c.digital_outputs[0].id = 42; }},
      {"PWM output count", [](Command& c) { c.pwm_output_count = 0; }},
      {"PWM output id", [](Command& c) { c.pwm_outputs[0].id = 42; }},
  }};
  for (const auto& malformation : malformations) {
    for (const bool bad_newest : {true, false}) {
      for (const bool bad_first : {true, false}) {
        SCOPED_TRACE(::testing::Message()
                     << malformation.name << ", malformed newest " << bad_newest
                     << ", malformed first " << bad_first);
        ASSERT_TRUE(apply_prior());
        const uint64_t prior = next - 1;
        const uint64_t good = bad_newest ? next : next + 1;
        const uint64_t bad = bad_newest ? next + 1 : next;
        next += 2;
        auto malformed = valid(kBad);
        malformation.apply(malformed);
        const int applied = rig.backend.applied;
        const uint64_t rejected =
            rig.gateway.snapshot().counters.rejected_command_count;
        const uint64_t received = rig.endpoint.udp_stats().received_frames;
        if (bad_first) send(bad, malformed);
        send(good, valid(kGood));
        if (!bad_first) send(bad, malformed);
        const auto state = tick();
        ASSERT_TRUE(state);
        ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 2u);
        EXPECT_TRUE(state->flags & kCommandActive);
        EXPECT_TRUE(rig.endpoint.drained().present);
        ASSERT_FALSE(rig.backend.last_requests.empty());
        if (bad_newest) {
          // Nothing applied: the prior command still drives.
          EXPECT_EQ(rig.backend.applied, applied);
          EXPECT_EQ(state->last_command_sequence, prior);
          EXPECT_EQ(state->counters.rejected_command_count, rejected + 1);
          EXPECT_FALSE(rig.endpoint.drained().accepted);
          EXPECT_DOUBLE_EQ(rig.backend.last_requests[0].demand, kPrior);
        } else {
          EXPECT_EQ(rig.backend.applied, applied + 1);
          EXPECT_EQ(state->last_command_sequence, good);
          EXPECT_EQ(state->counters.rejected_command_count, rejected);
          EXPECT_TRUE(rig.endpoint.drained().accepted);
          EXPECT_DOUBLE_EQ(rig.backend.last_requests[0].demand, kGood);
        }
      }
    }
  }

  // Across two ticks: a malformed command arriving alone after the one in
  // force is refused and counted, and the one in force drives to its own
  // expiry, then the gateway goes neutral.
  ASSERT_TRUE(apply_prior());
  const uint64_t prior = next - 1;
  const int applied = rig.backend.applied;
  const int neutrals = rig.backend.neutral;
  const uint64_t rejected =
      rig.gateway.snapshot().counters.rejected_command_count;
  auto malformed = valid(kBad);
  malformations[0].apply(malformed);
  const uint64_t received = rig.endpoint.udp_stats().received_frames;
  send(next++, malformed);
  auto state = tick();
  ASSERT_TRUE(state);
  ASSERT_EQ(rig.endpoint.udp_stats().received_frames - received, 1u);
  EXPECT_FALSE(rig.endpoint.drained().accepted);
  EXPECT_EQ(state->counters.rejected_command_count, rejected + 1);
  EXPECT_EQ(state->last_command_sequence, prior);
  EXPECT_TRUE(state->flags & kCommandActive);
  EXPECT_EQ(rig.backend.applied, applied);
  EXPECT_EQ(rig.backend.neutral, neutrals);
  const uint64_t expiry_us = rig.gateway.command_expiry_us();
  ASSERT_GT(expiry_us, now_us + 1);
  state = tick(expiry_us - 1 - now_us);
  ASSERT_TRUE(state);
  EXPECT_TRUE(state->flags & kCommandActive);
  EXPECT_EQ(rig.backend.neutral, neutrals);
  state = tick(1);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->flags & kCommandActive);
  EXPECT_GT(rig.backend.neutral, neutrals);
}

// Encode(state, buffer_) returns 0 when a State cannot be encoded (e.g. an
// unknown GatewayProgram). Endpoint::Tick must not transmit a 0-byte
// kHardwareState frame on the wire, and must keep sending normally once the
// State is encodable again.
// REQ-CONTRACT-02, REQ-CONTRACT-30
TEST(Endpoint, DoesNotSendZeroByteStateFrameWhenEncodeReturnsZero) {
  EndpointRig<SimBackend> rig{3014};
  ASSERT_TRUE(rig.Connect());

  // NOLINTNEXTLINE(clang-analyzer-optin.core.EnumCastOutOfRange)
  const auto invalid_program = static_cast<GatewayProgram>(
      static_cast<uint8_t>(kLastGatewayProgram) + 1);
  rig.gateway.SetBuild({0, invalid_program, false});
  std::array<uint8_t, kMaxStateSize> scratch{};
  ASSERT_EQ(Encode(rig.gateway.snapshot(), scratch), 0u);

  const uint64_t sent_before = rig.endpoint.udp_stats().sent_frames;
  EXPECT_EQ(rig.endpoint.Tick(1000, false),
            protocol::UdpStatus::kInvalidArgument);
  EXPECT_EQ(rig.endpoint.udp_stats().sent_frames, sent_before);

  rig.gateway.SetBuild({0, GatewayProgram::kSimGateway, false});
  ASSERT_EQ(rig.endpoint.Tick(2000, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.udp_stats().sent_frames, sent_before + 1);

  protocol::DecodedFrame frame;
  ASSERT_EQ(rig.companion.Receive(&frame), protocol::UdpStatus::kOk);
  EXPECT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
  EXPECT_GT(frame.payload_size, 0u);
  State state;
  ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
  EXPECT_EQ(state.sample_time_us, 2000u);
}

int pending_endpoint_recv_error = 0;
int TakeEndpointRecvError() {
  return std::exchange(pending_endpoint_recv_error, 0);
}

// Endpoint::Tick() surfaces permanent receive errors (ENETUNREACH, EBADF) via
// last_receive_status()/last_receive_error()/receive_needs_reopen() while
// ignoring transient ECONNREFUSED and continuing to drain frames.
// REQ-RT-22
TEST(Endpoint, SurfacesPermanentReceiveErrorsWhileIgnoringTransientErrors) {
  EndpointRig<SimBackend> rig{3015};
  ASSERT_TRUE(rig.Connect());

  // 1. Transient ECONNREFUSED: Tick records it with receive_needs_reopen()
  // false and continues draining subsequent queued frames.
  rig.endpoint.SetReceiveErrorSeam(&TakeEndpointRecvError);
  ASSERT_EQ(rig.companion.SendFrame(protocol::FrameType::kClockProbe, 0, 5000,
                                    nullptr, 0),
            protocol::UdpStatus::kOk);
  pending_endpoint_recv_error = ECONNREFUSED;
  ASSERT_EQ(rig.endpoint.Tick(1000, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.last_receive_status(),
            protocol::UdpStatus::kSocketError);
  EXPECT_EQ(rig.endpoint.last_receive_error(), ECONNREFUSED);
  EXPECT_FALSE(rig.endpoint.receive_needs_reopen());
  // Ensure the queued probe was still received (on this tick or the next once
  // loopback delivers it).
  uint64_t now_us = 2000;
  ASSERT_TRUE(Eventually([&] {
    EXPECT_EQ(rig.endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
    now_us += 1000;
    return rig.endpoint.peer_contact().frame_us != 0;
  }));
  EXPECT_EQ(rig.endpoint.last_receive_status(), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.last_receive_error(), 0);
  EXPECT_FALSE(rig.endpoint.receive_needs_reopen());

  // 2. Permanent ENETUNREACH: Tick breaks out of the receive loop and surfaces
  // receive_needs_reopen() == true.
  pending_endpoint_recv_error = ENETUNREACH;
  ASSERT_EQ(rig.endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.last_receive_status(),
            protocol::UdpStatus::kSocketError);
  EXPECT_EQ(rig.endpoint.last_receive_error(), ENETUNREACH);
  EXPECT_TRUE(rig.endpoint.receive_needs_reopen());
  now_us += 1000;

  // 3. Real EBADF from the OS socket (no seam): closing the underlying fd
  // causes TryReceive() to fail with EBADF; Close() + Reopen() restores it.
  rig.endpoint.SetReceiveErrorSeam(nullptr);
  const int endpoint_fd = rig.companion.EndpointFd();
  ASSERT_GE(endpoint_fd, 0);
  ASSERT_EQ(::close(endpoint_fd), 0);
  EXPECT_EQ(rig.endpoint.Tick(now_us, false),
            protocol::UdpStatus::kSocketError);
  EXPECT_EQ(rig.endpoint.last_receive_status(),
            protocol::UdpStatus::kSocketError);
  EXPECT_EQ(rig.endpoint.last_receive_error(), EBADF);
  EXPECT_TRUE(rig.endpoint.receive_needs_reopen());

  rig.endpoint.Close();
  ASSERT_EQ(rig.endpoint.Reopen(), protocol::UdpStatus::kOk);
  ASSERT_TRUE(rig.companion.Reconnect());
  now_us += 1000;
  ASSERT_EQ(rig.endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.last_receive_status(), protocol::UdpStatus::kOk);
  EXPECT_EQ(rig.endpoint.last_receive_error(), 0);
  EXPECT_FALSE(rig.endpoint.receive_needs_reopen());
}

// A transfer whose serialized payload and CRC are valid but whose
// ConfigChunkHeader::config_id does not match TryConfigurationId(parsed) must
// be rejected before Gateway::BeginReconfigure is called, keeping the active
// configuration untouched and stamping the rejected hdr.config_id on the ACK.
// REQ-SAFE-21, REQ-CONTRACT-05
TEST(Endpoint, MismatchedHeaderConfigIdRefusalPreservesActiveConfig) {
  EndpointRig rig{3016};
  ASSERT_TRUE(rig.Connect());

  const auto active = SwerveConfig(true);
  const auto accepted =
      PushConfig(rig.endpoint, rig.gateway, rig.companion, active, false);
  ASSERT_TRUE(accepted.has_value());
  ASSERT_EQ(accepted->status, ConfigAckStatus::kOk);
  ASSERT_EQ(accepted->config_id, ConfigurationId(active));
  const int configures_before = rig.backend.configure_calls;

  auto other = active;
  other.motors[0].slots[0].p = 7.5;
  const uint64_t other_id = ConfigurationId(other);
  ASSERT_NE(other_id, ConfigurationId(active));
  const uint64_t wrong_id = other_id ^ 0x55AAULL;
  ASSERT_NE(wrong_id, 0u);
  ASSERT_NE(wrong_id, other_id);

  auto chunks = CreateConfigChunks(other, 200);
  ASSERT_GT(chunks.size(), 1u);
  StampConfigId(chunks, wrong_id);
  SendChunks(rig.companion, chunks, 3000);

  uint64_t now_us = 4000;
  const auto ack = AwaitAck(rig.endpoint, rig.companion, now_us);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
  EXPECT_EQ(ack->config_id, wrong_id);
  EXPECT_NE(ack->reason[0], '\0');

  // The gateway never replaced its active config or touched the backend.
  EXPECT_EQ(rig.backend.configure_calls, configures_before);
  EXPECT_EQ(rig.gateway.config(), active);
  const auto state = TickForState(rig.endpoint, rig.companion, now_us, true);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->config_id, ConfigurationId(active));
  EXPECT_TRUE(state->flags & kConfigured);
  EXPECT_TRUE(rig.gateway.Accept(Request(rig.gateway), 1, now_us));
}

// Every config refusal ACK (CRC mismatch, malformed payload, inconsistent
// chunk metadata, ceiling exceeded, mismatched hdr.config_id) carries the
// rejected transfer's nonzero hdr.config_id so HardwareNode matches it instead
// of dropping ACKs with config_id == 0 and retrying at 50 ms forever.
// REQ-CONTRACT-04, REQ-OPS-20
TEST(Endpoint, RefusalAcksCarryTransferConfigId) {
  EndpointRig rig{3017};
  ASSERT_TRUE(rig.Connect());

  uint64_t now_us = 1000;
  const auto send_and_await_ack =
      [&](const std::vector<std::vector<uint8_t>>& chunks) {
        SendChunks(rig.companion, chunks, now_us);
        return AwaitAck(rig.endpoint, rig.companion, now_us);
      };

  const auto base = SwerveConfig(true);
  const uint64_t base_id = ConfigurationId(base);

  // 1. kInvalidCrc
  {
    SCOPED_TRACE("kInvalidCrc");
    auto chunks = CreateConfigChunks(base, 200);
    chunks.front().back() ^= 0xFF;
    const auto ack = send_and_await_ack(chunks);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kInvalidCrc);
    EXPECT_EQ(ack->config_id, base_id);
  }

  // 2. kMalformed (undeserializable bytes with valid CRC)
  {
    SCOPED_TRACE("kMalformed_deserialize");
    constexpr uint64_t kMalformedId = 0x1122334455667788ULL;
    const std::array<uint8_t, 8> garbage{9, 8, 7, 6, 5, 4, 3, 2};
    std::vector<uint8_t> chunk(sizeof(ConfigChunkHeader) + garbage.size());
    ConfigChunkHeader hdr{};
    hdr.config_id = kMalformedId;
    hdr.total_crc32 = ComputeCrc32(garbage);
    hdr.total_bytes = static_cast<uint32_t>(garbage.size());
    hdr.chunk_index = 0;
    hdr.chunk_count = 1;
    hdr.chunk_bytes = static_cast<uint32_t>(garbage.size());
    EncodeConfigChunkHeader(hdr, chunk.data());
    std::memcpy(chunk.data() + sizeof(ConfigChunkHeader), garbage.data(),
                garbage.size());
    const auto ack = send_and_await_ack({chunk});
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, kMalformedId);
  }

  // 3. kMalformed (inconsistent chunk metadata mid-transfer)
  {
    SCOPED_TRACE("kMalformed_inconsistent_metadata");
    auto chunks = CreateConfigChunks(base, 200);
    ASSERT_GT(chunks.size(), 2u);
    auto bad_second = chunks[1];
    ConfigChunkHeader hdr = DecodeConfigChunkHeader(bad_second.data());
    ++hdr.total_bytes;
    EncodeConfigChunkHeader(hdr, bad_second.data());
    const auto ack = send_and_await_ack({chunks[0], bad_second});
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, base_id);
  }

  // 4. kCeilingExceeded
  {
    SCOPED_TRACE("kCeilingExceeded");
    auto ceiling = base;
    ceiling.motors[0].stator_limit_a = kCeilingMaxStatorCurrentA + 10.0;
    const uint64_t ceiling_id = ConfigurationId(ceiling);
    const auto ack = send_and_await_ack(CreateConfigChunks(ceiling, 200));
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kCeilingExceeded);
    EXPECT_EQ(ack->config_id, ceiling_id);
  }

  // 5. kMalformed (mismatched hdr.config_id)
  {
    SCOPED_TRACE("kMalformed_id_mismatch");
    constexpr uint64_t kWrongId = 0xDEADBEEF12345678ULL;
    auto chunks = CreateConfigChunks(base, 200);
    StampConfigId(chunks, kWrongId);
    const auto ack = send_and_await_ack(chunks);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kMalformed);
    EXPECT_EQ(ack->config_id, kWrongId);
  }

  // 6. Recovery: a valid push still succeeds cleanly afterward.
  {
    SCOPED_TRACE("recovery");
    const auto ack = send_and_await_ack(CreateConfigChunks(base, 200));
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
    EXPECT_EQ(ack->config_id, base_id);
  }
}

// REQ-RT-13: Endpoint::Tick emits exactly one kHardwareState frame per gateway
// tick across unconfigured-disabled, configured-disabled, enabled, and
// disabled-again operation.
TEST(Endpoint, EmitsExactlyOneStatePerTickWhileDisabledAndEnabled) {
  EndpointRig<SimBackend> rig{3018};
  ASSERT_TRUE(rig.Connect());

  constexpr uint64_t kPeriodUs = 5'000;
  uint64_t now_us = 10'000;
  uint64_t next_expected_seq = 0;

  const auto check_phase = [&](const char* label, std::size_t count,
                               bool enabled, bool configured) {
    SCOPED_TRACE(label);
    const uint64_t sent_before = rig.endpoint.udp_stats().sent_frames;
    std::vector<uint64_t> expected_times;
    expected_times.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      now_us += kPeriodUs;
      expected_times.push_back(now_us);
      ASSERT_EQ(rig.endpoint.Tick(now_us, enabled), protocol::UdpStatus::kOk);
    }
    EXPECT_EQ(rig.endpoint.udp_stats().sent_frames - sent_before, count);

    // Trailing DriverStation sentinel bounds the batch in loopback order so a
    // dropped State fails immediately instead of waiting on a hang deadline.
    const uint64_t sentinel_us = now_us + 1;
    const std::array<uint8_t, 1> sentinel{0x5A};
    ASSERT_EQ(
        rig.endpoint.SendFrame(protocol::FrameType::kDriverStation, sentinel_us,
                               sentinel.data(), sentinel.size()),
        protocol::UdpStatus::kOk);

    std::vector<State> states;
    std::vector<uint64_t> sequences;
    uint64_t sentinel_seq = 0;
    protocol::DecodedFrame frame;
    while (rig.companion.Receive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type == protocol::FrameType::kDriverStation &&
          frame.header.monotonic_time_us == sentinel_us) {
        sentinel_seq = frame.header.sequence;
        break;
      }
      ASSERT_EQ(frame.header.type, protocol::FrameType::kHardwareState);
      State state{};
      ASSERT_TRUE(Decode({frame.payload, frame.payload_size}, state));
      states.push_back(state);
      sequences.push_back(frame.header.sequence);
    }
    ASSERT_NE(sentinel_seq, 0u);
    ASSERT_EQ(states.size(), count);
    for (std::size_t i = 0; i < count; ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(states[i].sample_time_us, expected_times[i]);
      EXPECT_EQ((states[i].flags & kEnabled) != 0, enabled);
      EXPECT_EQ((states[i].flags & kConfigured) != 0, configured);
      if (next_expected_seq != 0) {
        EXPECT_EQ(sequences[i], next_expected_seq + i);
      } else if (i > 0) {
        EXPECT_EQ(sequences[i], sequences[i - 1] + 1);
      }
    }
    next_expected_seq = sentinel_seq + 1;
  };

  check_phase("unconfigured disabled", 4, /*enabled=*/false,
              /*configured=*/false);
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  check_phase("configured disabled", 8, /*enabled=*/false, /*configured=*/true);
  check_phase("configured enabled", 8, /*enabled=*/true, /*configured=*/true);
  check_phase("disabled again", 4, /*enabled=*/false, /*configured=*/true);
}

int g_ack_send_error = 0;
int g_state_send_error = 0;
int g_state_send_attempts = 0;
int EndpointSendErrorSeam(protocol::FrameType type) {
  if (type == protocol::FrameType::kHardwareConfigAck) {
    return g_ack_send_error;
  }
  if (type == protocol::FrameType::kHardwareState) {
    ++g_state_send_attempts;
    return g_state_send_error;
  }
  return 0;
}

// A kSocketError from SendAck must never be masked behind a later kWouldBlock
// State send, and a permanent SendAck error (SendErrorNeedsNewSocket, e.g.
// ENETUNREACH) must skip sending State so its fatal status and errno reach
// SocketRetry intact.
// REQ-CONTRACT-04, REQ-RT-22
TEST(Endpoint,
     AckSocketErrorIsNotMaskedByStateWouldBlockAndFatalAckSkipsState) {
  EndpointRig rig{3018};
  ASSERT_TRUE(rig.Connect());

  // Push a valid config so Endpoint queues an ACK and tries to send it.
  const auto cfg = SwerveConfig(true);
  SendChunks(rig.companion, CreateConfigChunks(cfg));

  // 1. Transient SendAck kSocketError (ECONNREFUSED) + State kWouldBlock:
  // State send still runs, but Worse() prioritizes kSocketError over
  // kWouldBlock.
  g_ack_send_error = ECONNREFUSED;
  g_state_send_error = EAGAIN;
  g_state_send_attempts = 0;
  rig.endpoint.SetSendErrorSeam(&EndpointSendErrorSeam);
  uint64_t now_us = 2000;
  ASSERT_TRUE(Eventually([&] {
    const auto status = rig.endpoint.Tick(now_us, false);
    now_us += 1000;
    if (!rig.gateway.configured()) return false;
    EXPECT_EQ(status, protocol::UdpStatus::kSocketError);
    return true;
  }));
  EXPECT_GT(g_state_send_attempts, 0);

  // 2. Permanent SendAck kSocketError (ENETUNREACH, SendErrorNeedsNewSocket)
  // on the queued ACK retry at the start of Tick: skips State send entirely
  // and returns kSocketError (cannot be masked by EAGAIN or overwritten by a
  // transient State send error).
  g_ack_send_error = ENETUNREACH;
  g_state_send_error = EAGAIN;
  g_state_send_attempts = 0;
  EXPECT_EQ(rig.endpoint.Tick(now_us, false),
            protocol::UdpStatus::kSocketError);
  EXPECT_EQ(g_state_send_attempts, 0);
  now_us += 1000;

  // 3. Once the error clears, the still-queued ACK and State both go out.
  rig.endpoint.SetSendErrorSeam(nullptr);
  ASSERT_EQ(rig.endpoint.Tick(now_us, false), protocol::UdpStatus::kOk);
  const auto ack = ReceiveAck(rig.companion);
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, ConfigAckStatus::kOk);
  EXPECT_EQ(ack->config_id, ConfigurationId(cfg));
}

uint64_t g_advancing_endpoint_clock_us = 0;
uint64_t AdvancingEndpointClock() {
  g_advancing_endpoint_clock_us += 25;
  return g_advancing_endpoint_clock_us;
}

// REQ-RT-25: While steadily enabled, Endpoint::Tick drains and accepts ready
// UDP commands before Gateway::Tick steps/reads the backend so commands apply
// on the current 5 ms tick (not one tick later), and stays active when a
// real-time Gateway clock advances between Accept() and Tick().
TEST(Endpoint, AppliesReadyCommandOnCurrentTickEvenWithAdvancingClock) {
  EndpointRig<SimBackend> rig{3021};
  ASSERT_TRUE(rig.gateway.Reconfigure(SwerveConfig(true)));
  ASSERT_TRUE(rig.ConnectSynchronous());
  g_advancing_endpoint_clock_us = 10'000;
  rig.gateway.SetClock(&AdvancingEndpointClock);

  const auto receive_state = [&]() -> std::optional<State> {
    protocol::DecodedFrame frame{};
    while (rig.companion.TryReceive(&frame) == protocol::UdpStatus::kOk) {
      if (frame.header.type != protocol::FrameType::kHardwareState) continue;
      State state{};
      if (Decode({frame.payload, frame.payload_size}, state)) return state;
    }
    return std::nullopt;
  };

  ASSERT_EQ(rig.endpoint.Tick(10'000, /*enabled=*/true),
            protocol::UdpStatus::kOk);
  const auto initial = receive_state();
  ASSERT_TRUE(initial.has_value());
  ASSERT_TRUE(initial->flags & kEnabled);
  ASSERT_DOUBLE_EQ(initial->motors[0].velocity_rps, 0.0);

  Command cmd = Request(rig.gateway);
  cmd.motors[0].demand = 7.5;
  SendCommand(rig.companion, cmd, 15'000, protocol::kFlagNone, /*sequence=*/1);
  g_advancing_endpoint_clock_us = 15'000;

  ASSERT_EQ(rig.endpoint.Tick(15'000, /*enabled=*/true),
            protocol::UdpStatus::kOk);
  const auto stepped = receive_state();
  ASSERT_TRUE(stepped.has_value());
  EXPECT_TRUE(rig.endpoint.drained().accepted);
  EXPECT_TRUE(stepped->flags & kCommandActive);
  EXPECT_EQ(stepped->last_command_sequence, 1u);
  EXPECT_DOUBLE_EQ(stepped->motors[0].velocity_rps, 7.5);
  EXPECT_EQ(rig.gateway.last_command_expiry().count, 0u);
}

}  // namespace
}  // namespace talos::hardware
