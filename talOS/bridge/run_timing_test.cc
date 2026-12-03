// Run() wall-clock timing against real time and loopback UDP (the integration
// tier, docs/TESTING.md §2, §6.7): isolated into an exclusive target so
// parallel Bazel jobs on 3-vCPU macOS CI do not starve StallMeter's 1 ms
// host-qualification probe. What holds on any host, counted rather than
// timed, is in run_test.cc.

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <thread>
#include <vector>

#include "talOS/bridge/node.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/hardware/merge.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/host_qualification.h"

namespace talos::hardware {
namespace {
using namespace bridge_test;  // NOLINT(google-build-using-namespace)

// Under Run(), with one request and nothing after it, the heartbeats and the
// owner timeout's neutral command still go out on their own. The bounds are
// the requirement's: each frame no earlier than its duty, and before the
// gateway's command_timeout_us would have expired the last one.
// NextDutyUsIsWhenTickNextHasWork pins the exact instants; this proves Run()
// sleeps until them rather than past them.
// REQ-SAFE-15
// REQ-RT-20
TEST(HardwareNodeTest, RunSendsHeartbeatsAndTheTimeoutNeutralOnItsOwn) {
  auto cfg = config::ParseRobotConfigString(kTrustToml);
  const uint16_t roller = cfg.subsystems.at("intake").motors[0];
  Link link;
  ASSERT_TRUE(link.Open(cfg));
  HardwareNode& node = link.node.value();
  ipc::Subscriber<Packet> states{
      kStateTopic,
      RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST}};
  ipc::Publisher<Packet> pub{RequestTopic("intake")};
  std::vector<SentCommand> commands;
  talos::process::StallMeter host;
  {
    RunningBridge run{node};
    ASSERT_TRUE(
        SendState(link.gateway, TrustState(NodeConfigId(cfg), 11, 1, 1000)));
    ASSERT_TRUE(WaitFor([&] { return Forwarded(states, 1000); }));
    PublishCommand(pub, IntakeRequest(cfg, 4.0));
    do {
      auto sent = NextCommand(link.gateway);
      ASSERT_TRUE(sent) << "after " << commands.size() << " commands";
      commands.push_back(*sent);
    } while (MotorOf(commands.back().command, roller).mode != Mode::kNeutral);
  }
  const uint64_t heartbeat_us = node.heartbeat_us();
  const uint64_t command_timeout_us = cfg.hardware.command_timeout_us;
  const uint64_t timeout_us = OwnerTimeoutUs(5000, command_timeout_us);
  // Judged only on a host whose stalls are well inside the margin the
  // bounds below leave (the neutral's: command_timeout_us less the owner
  // timeout); otherwise the host, not the bridge, is unqualified.
  const uint64_t stall_us = host.Stop();
  const uint64_t max_stall_us = (command_timeout_us - timeout_us) / 2;
  if (stall_us >= max_stall_us) {
    ::testing::Test::RecordProperty("host_unqualified", "true");
  }
  ASSERT_LT(stall_us, max_stall_us)
      << "[HOST_UNQUALIFIED] host unqualified: an ordinary thread's 1 ms sleep "
         "overran by "
      << stall_us << " us (limit " << max_stall_us << " us)";
  // The request's command, at least one heartbeat, the neutral command.
  ASSERT_GE(commands.size(), 3u);
  for (std::size_t i = 1; i + 1 < commands.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(MotorOf(commands[i].command, roller).mode, Mode::kVoltage);
    const uint64_t gap_us = commands[i].sent_us - commands[i - 1].sent_us;
    EXPECT_GE(gap_us, heartbeat_us);
    EXPECT_LT(gap_us, command_timeout_us);
  }
  const uint64_t neutral_after_us =
      commands.back().sent_us - commands.front().sent_us;
  EXPECT_GT(neutral_after_us, timeout_us);
  EXPECT_LT(neutral_after_us, command_timeout_us);
}

// The launcher kills a running node whose dispatch count stops for its
// heartbeat timeout. Run() stores the count on every pass (its count-based
// proof is RunStoresRegistryProgressEveryPass in run_test.cc); this bounds
// how long, in wall time, the count goes without moving. With no gateway
// the count still moves: /hw/status is published every kStatusPeriodUs
// (20 ms).
// REQ-RT-18
TEST(HardwareNodeTest, RunKeepsRegistryProgressCurrent) {
  // The launcher kills the bridge as stalled once its count is one
  // heartbeat timeout old: HeartbeatTimeout([robot] period_us,
  // --heartbeat-periods), 10 x 5 ms, raised to its floor
  // kMinHeartbeatTimeout (500 ms, talOS/launcher/supervision_policy.h).
  // The soak SIGSTOPs hardware_node for STALL_S (300 ms,
  // bench/main_processor/simulation/soak_test.py) and the launcher must
  // not restart it, so the gap before a stop plus the stop stays under the
  // timeout: 500 - 300 ms. A change to either constant changes this one.
  constexpr std::chrono::milliseconds kMaxGap{500 - 300};
  // Tells a store on every pass (a 20 ms status, a 10 ms longest wait) from
  // one only at the 250 ms full sample, however slowly a sanitizer build
  // ticks.
  constexpr std::chrono::milliseconds kMaxMedianGap{100};
  auto cfg = talos::config::ParseRobotConfigString(kTestToml);
  Link link;
  ASSERT_TRUE(link.Open(cfg, /*open_gateway=*/false));
  HardwareNode& node = link.node.value();
  talos::process::StallMeter host;
  std::thread runner([&node] { node.Run(1); });
  std::optional<introspect::RegistryReader> reader;
  std::optional<std::uint64_t> last_dispatch;
  auto last_change = std::chrono::steady_clock::now();
  std::vector<std::chrono::steady_clock::duration> gaps;
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds{1};
  while (std::chrono::steady_clock::now() < end) {
    if (!reader) reader = introspect::RegistryReader::open();
    if (reader) {
      for (const auto& row : reader->nodes()) {
        if (row.name != kNodeName ||
            row.pid != static_cast<std::uint64_t>(getpid()) ||
            row.dispatch_count == 0)
          continue;
        const auto now = std::chrono::steady_clock::now();
        if (last_dispatch && row.dispatch_count != *last_dispatch)
          gaps.push_back(now - last_change);
        if (!last_dispatch || row.dispatch_count != *last_dispatch) {
          last_dispatch = row.dispatch_count;
          last_change = now;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  runner.join();
  ASSERT_GT(gaps.size(), 10u);
  std::sort(gaps.begin(), gaps.end());
  // The median is judged on any host: a stall lengthens only the few gaps
  // it falls in.
  EXPECT_LT(gaps[gaps.size() / 2], kMaxMedianGap);
  // The worst gap is judged only on a host whose own stalls leave half the
  // bound to the bridge; otherwise the host, not the bridge, is
  // unqualified.
  const uint64_t stall_us = host.Stop();
  const uint64_t max_stall_us =
      std::chrono::duration_cast<std::chrono::microseconds>(kMaxGap / 2)
          .count();
  if (stall_us >= max_stall_us) {
    ::testing::Test::RecordProperty("host_unqualified", "true");
  }
  ASSERT_LT(stall_us, max_stall_us)
      << "[HOST_UNQUALIFIED] host unqualified: an ordinary thread's 1 ms sleep "
         "overran by "
      << stall_us << " us (limit " << max_stall_us << " us)";
  EXPECT_LT(gaps.back(), kMaxGap);
}

}  // namespace
}  // namespace talos::hardware
