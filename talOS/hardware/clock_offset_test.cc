#include "talOS/hardware/clock_offset.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <random>
#include <vector>

namespace talos::hardware {
namespace {

using Estimator = ClockOffsetEstimator;

// The gateway's clock starts near zero at boot; the bridge's reads node time.
constexpr std::uint64_t kGatewayStartUs = 1000;
constexpr std::uint64_t kBridgeStartUs = 50'000'000;
constexpr std::int64_t kTrueOffsetUs =
    static_cast<std::int64_t>(kBridgeStartUs - kGatewayStartUs);

TEST(ClockOffset, InvalidUntilEnoughSamplesThenTheMinimumDelay) {
  Estimator clock;
  EXPECT_FALSE(clock.converged());
  EXPECT_EQ(clock.boot_id(), 0u);
  EXPECT_EQ(clock.window_count(), 0u);

  // One-way latencies from 300 to 1200 us: the offset is the true one plus
  // the smallest, and the spread is the largest minus the smallest.
  const std::uint64_t latencies[] = {900, 300, 700, 1200, 450, 300, 800, 650};
  static_assert(std::size(latencies) == Estimator::kConvergedSamples);
  for (std::size_t i = 0; i < std::size(latencies); ++i) {
    EXPECT_FALSE(clock.converged()) << "converged after " << i << " samples";
    const std::uint64_t sample = kGatewayStartUs + 5000 * i;
    ASSERT_TRUE(clock.Observe(3, sample,
                              kBridgeStartUs + 5000 * i + latencies[i],
                              /*answers_probe=*/false));
  }
  EXPECT_TRUE(clock.converged());
  EXPECT_EQ(clock.boot_id(), 3u);
  EXPECT_EQ(clock.window_count(), Estimator::kConvergedSamples);
  EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + 300);
  EXPECT_EQ(clock.spread_us(), 1200u - 300u);
  EXPECT_EQ(clock.resets_count(), 0u);
  EXPECT_EQ(clock.ignored_count(), 0u);
}

TEST(ClockOffset, AGatewayRebootRestartsTheWindow) {
  Estimator clock;
  for (std::uint64_t i = 0; i < 20; ++i) {
    clock.Observe(3, kGatewayStartUs + 5000 * i,
                  kBridgeStartUs + 5000 * i + 200, /*answers_probe=*/false);
  }
  ASSERT_TRUE(clock.converged());
  ASSERT_EQ(clock.offset_us(), kTrueOffsetUs + 200);

  // Boot 4 restarts the gateway clock at 1000 again, 10 s later in node time,
  // and with a slower link: the old boot's 200 us minimum must not survive.
  const std::uint64_t reboot_us = kBridgeStartUs + 10'000'000;
  ASSERT_TRUE(clock.Observe(4, kGatewayStartUs, reboot_us + 600,
                            /*answers_probe=*/true));
  EXPECT_FALSE(clock.converged());
  EXPECT_EQ(clock.boot_id(), 4u);
  EXPECT_EQ(clock.window_count(), 1u);
  EXPECT_EQ(clock.resets_count(), 1u);
  EXPECT_EQ(clock.spread_us(), 0u);
  for (std::uint64_t i = 1; i < Estimator::kConvergedSamples; ++i) {
    EXPECT_FALSE(clock.converged());
    ASSERT_TRUE(clock.Observe(4, kGatewayStartUs + 5000 * i,
                              reboot_us + 5000 * i + 600,
                              /*answers_probe=*/false));
  }
  EXPECT_TRUE(clock.converged());
  EXPECT_EQ(clock.offset_us(),
            static_cast<std::int64_t>(reboot_us - kGatewayStartUs) + 600);
}

// A datagram delayed from a boot the gateway has left must not restart the
// window back onto it: it is ignored, however high its sample time and
// whether or not the caller says it answers a probe (the left boot's gateway
// answered them until it stopped). Only the last BootHistory::kRetiredBoots
// boots are remembered.
// REQ-SAFE-11
TEST(ClockOffset, ARetiredBootIsIgnored) {
  Estimator clock;
  ASSERT_TRUE(
      clock.Observe(3, 900'000'000, kBridgeStartUs, /*answers_probe=*/false));
  ASSERT_TRUE(clock.Observe(4, 1000, kBridgeStartUs + 5000,
                            /*answers_probe=*/true));
  EXPECT_FALSE(clock.Observe(3, 900'005'000, kBridgeStartUs + 6000,
                             /*answers_probe=*/true));
  EXPECT_EQ(clock.boot_id(), 4u);
  EXPECT_EQ(clock.window_count(), 1u);
  EXPECT_EQ(clock.resets_count(), 1u);
  EXPECT_EQ(clock.ignored_count(), 1u);
  EXPECT_TRUE(
      clock.Observe(4, 6000, kBridgeStartUs + 10000, /*answers_probe=*/false));

  // Boots 5..8 push boot 3 out of the retired set; boot 4 is still in it.
  for (std::uint64_t boot = 5; boot <= 8; ++boot) {
    ASSERT_TRUE(clock.Observe(boot, 1000, kBridgeStartUs + 20000 * boot,
                              /*answers_probe=*/true));
  }
  EXPECT_FALSE(clock.Observe(4, 11000, kBridgeStartUs + 200000,
                             /*answers_probe=*/true));
  EXPECT_TRUE(clock.Observe(3, 1000, kBridgeStartUs + 210000,
                            /*answers_probe=*/true));
  EXPECT_EQ(clock.boot_id(), 3u);
}

// One State of an unseen boot while the current boot streams, with no
// evidence that its gateway answers the bridge, enters nothing: the live
// boot keeps its window and every later sample. With that evidence (the
// caller's answers_probe), the unseen boot is entered and the left one is
// retired. With no boot current, the first State enters its boot.
// REQ-SAFE-11
TEST(ClockOffset, AnUnseenBootEntersOnlyOnAnAnsweredProbe) {
  Estimator clock;
  for (std::uint64_t i = 0; i < 20; ++i) {
    ASSERT_TRUE(clock.Observe(3, kGatewayStartUs + 5000 * i,
                              kBridgeStartUs + 5000 * i,
                              /*answers_probe=*/false));
  }
  EXPECT_FALSE(clock.Observe(99, 7, kBridgeStartUs + 5000ULL * 19 + 1000,
                             /*answers_probe=*/false));
  for (std::uint64_t i = 20; i < 220; ++i) {
    ASSERT_TRUE(clock.Observe(3, kGatewayStartUs + 5000 * i,
                              kBridgeStartUs + 5000 * i,
                              /*answers_probe=*/false))
        << "sample " << i;
  }
  EXPECT_EQ(clock.boot_id(), 3u);
  EXPECT_EQ(clock.resets_count(), 0u);
  EXPECT_EQ(clock.window_count(), Estimator::kWindowSamples);
  const std::uint64_t at_us = kBridgeStartUs + 5000ULL * 221;
  EXPECT_TRUE(clock.Observe(99, 8, at_us, /*answers_probe=*/true));
  EXPECT_EQ(clock.boot_id(), 99u);
  EXPECT_FALSE(clock.Observe(3, kGatewayStartUs + 5000ULL * 221, at_us + 1,
                             /*answers_probe=*/true));
  EXPECT_EQ(clock.boot_id(), 99u);
}

TEST(ClockOffset, DuplicateAndReorderedSamplesAreIgnored) {
  Estimator clock;
  for (std::uint64_t i = 0; i < 10; ++i) {
    clock.Observe(3, kGatewayStartUs + 5000 * i,
                  kBridgeStartUs + 5000 * i + 500, /*answers_probe=*/false);
  }
  const std::uint64_t last_sample = kGatewayStartUs + 5000ULL * 9;
  ASSERT_EQ(clock.offset_us(), kTrueOffsetUs + 500);

  // A duplicate of the last frame and the frame before it, both delivered
  // again 3 ms late (a retransmit, a reordering switch). Taken in, either
  // would widen the spread and keep a sample the gateway's own clock says
  // is not new.
  const std::uint64_t late_us = kBridgeStartUs + 5000ULL * 9 + 3500;
  EXPECT_FALSE(clock.Observe(3, last_sample, late_us, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(3, last_sample - 5000, late_us + 10,
                             /*answers_probe=*/false));
  EXPECT_EQ(clock.ignored_count(), 2u);
  EXPECT_EQ(clock.window_count(), 10u);
  EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + 500);
  EXPECT_EQ(clock.spread_us(), 0u);

  // The next fresh frame is taken.
  EXPECT_TRUE(clock.Observe(3, last_sample + 5000,
                            kBridgeStartUs + 5000ULL * 10 + 400,
                            /*answers_probe=*/false));
  EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + 400);
  EXPECT_EQ(clock.window_count(), 11u);
}

// Either sign of clock drift must move the window's minimum: fast clocks
// retire the old minimum, while slow clocks immediately use the newest.
TEST(ClockOffset, FollowsBridgeClockDriftInEitherDirection) {
  const std::uint64_t n = 3 * Estimator::kWindowSamples;
  for (const std::int64_t drift : {-1, 1}) {
    Estimator clock;
    for (std::uint64_t i = 0; i < n; ++i) {
      clock.Observe(3, kGatewayStartUs + 5000 * i,
                    kBridgeStartUs + (5000 + drift) * i,
                    /*answers_probe=*/false);
    }
    const std::int64_t minimum_index =
        drift > 0 ? n - Estimator::kWindowSamples : n - 1;
    EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + drift * minimum_index);
    EXPECT_EQ(clock.spread_us(), Estimator::kWindowSamples - 1);
    EXPECT_EQ(clock.window_count(), Estimator::kWindowSamples);
  }
}

// A single slow frame widens the spread but never moves the offset, and it
// leaves the window after kWindowSamples more.
TEST(ClockOffset, ALatencySpikeOnlyWidensTheSpreadUntilItAgesOut) {
  Estimator clock;
  std::uint64_t i = 0;
  auto observe = [&](std::uint64_t latency_us) {
    clock.Observe(3, kGatewayStartUs + 5000 * i,
                  kBridgeStartUs + 5000 * i + latency_us,
                  /*answers_probe=*/false);
    ++i;
  };
  for (int k = 0; k < 10; ++k) observe(250);
  observe(8250);
  EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + 250);
  EXPECT_EQ(clock.spread_us(), 8000u);
  for (std::size_t k = 0; k + 1 < Estimator::kWindowSamples; ++k) {
    observe(250);
  }
  EXPECT_EQ(clock.spread_us(), 8000u) << "the spike is still in the window";
  observe(250);
  EXPECT_EQ(clock.spread_us(), 0u);
  EXPECT_EQ(clock.offset_us(), kTrueOffsetUs + 250);
}

TEST(ClockOffset, ConstantDelaySpreadIsNotAnAccuracyBound) {
  Estimator estimator;
  for (uint64_t i = 0; i < 8; ++i) {
    estimator.Observe(1, 1000 + i * 5000, 11000 + i * 5000,
                      /*answers_probe=*/false);
  }
  ASSERT_TRUE(estimator.converged());
  EXPECT_EQ(estimator.spread_us(), 0u);
  // True offset is 7000 us; constant 3000 us transport delay is invisible.
  EXPECT_GT(estimator.offset_us() - 7000,
            static_cast<int64_t>(estimator.spread_us()));
  EXPECT_FALSE(estimator.accuracy_valid());
}

TEST(ClockOffset, CausalBoundContainsErrorWithOffsetDelayJitterAndAsymmetry) {
  for (const int64_t offset : {-500000, 0, 900000}) {
    for (const uint64_t forward : {0u, 100u, 5000u, 30000u}) {
      for (const uint64_t reverse : {0u, 300u, 7000u, 40000u}) {
        Estimator estimator;
        for (uint64_t i = 0; i < 500; ++i) {
          const uint64_t send = 2000000 + i * 20000;
          const uint64_t gateway_sample =
              send + forward + (i * 97 % 1000) + 5000 - offset;
          const uint64_t receive =
              gateway_sample + offset + reverse + (i * 71 % 2000) + 1000;
          ASSERT_TRUE(estimator.Observe(1, gateway_sample, receive,
                                        /*answers_probe=*/false));
          estimator.ObserveExchange(1, send, gateway_sample, receive);
          ASSERT_TRUE(estimator.accuracy_valid());
          const auto error = estimator.bounded_offset_us() - offset;
          EXPECT_LE(error, static_cast<int64_t>(estimator.uncertainty_us()));
          EXPECT_GE(error, -static_cast<int64_t>(estimator.uncertainty_us()));
        }
        EXPECT_TRUE(estimator.converged());
      }
    }
  }
}

TEST(ClockOffset, ExchangeExpiresAndResetsWithBoot) {
  Estimator estimator;
  estimator.Observe(1, 1000, 10000, /*answers_probe=*/false);
  estimator.ObserveExchange(1, 8000, 1000, 10000);
  ASSERT_TRUE(estimator.accuracy_valid());
  ASSERT_NE(estimator.bounded_offset_us(), 0);
  ASSERT_GT(estimator.round_trip_us(), 0u);
  ASSERT_GT(estimator.uncertainty_us(), 0u);
  estimator.Observe(1, 1001001, 1010001, /*answers_probe=*/false);
  EXPECT_FALSE(estimator.accuracy_valid());
  EXPECT_EQ(estimator.bounded_offset_us(), 0);
  EXPECT_EQ(estimator.round_trip_us(), 0u);
  EXPECT_EQ(estimator.uncertainty_us(), 0u);
  estimator.ObserveExchange(1, 1008000, 1001001, 1010001);
  ASSERT_TRUE(estimator.accuracy_valid());
  estimator.Observe(2, 1, 1015000, /*answers_probe=*/true);
  EXPECT_FALSE(estimator.accuracy_valid());
  EXPECT_EQ(estimator.bounded_offset_us(), 0);
  EXPECT_EQ(estimator.round_trip_us(), 0u);
  EXPECT_EQ(estimator.uncertainty_us(), 0u);
  estimator.ObserveExchange(1, 1010000, 1, 1015000);
  EXPECT_FALSE(estimator.accuracy_valid());
  EXPECT_EQ(estimator.bounded_offset_us(), 0);
  EXPECT_EQ(estimator.round_trip_us(), 0u);
  EXPECT_EQ(estimator.uncertainty_us(), 0u);
}

// REQ-CONTRACT-23, REQ-OPS-20
TEST(ClockOffset, ExpireClearsStaleExchangeWithoutNewObserve) {
  // No prior observations: Expire is a safe no-op across extreme timestamps.
  {
    Estimator estimator;
    estimator.Expire(0);
    estimator.Expire(Estimator::kExchangeLifetimeUs + 1);
    estimator.Expire(std::numeric_limits<std::uint64_t>::max());
    EXPECT_FALSE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.bounded_offset_us(), 0);
    EXPECT_EQ(estimator.round_trip_us(), 0u);
    EXPECT_EQ(estimator.uncertainty_us(), 0u);
  }

  // Single exchange: backward timestamps do not underflow or clear validity,
  // exact lifetime keeps the bound valid (with drift propagated), and 1 us
  // past lifetime clears accuracy_valid() and zeroes all bound fields without
  // an intervening Observe().
  {
    constexpr std::uint64_t kT1 = 8'000;
    constexpr std::uint64_t kT2 = 1'000;
    constexpr std::uint64_t kT4 = 10'000;
    Estimator estimator;
    ASSERT_TRUE(estimator.Observe(1, kT2, kT4, /*answers_probe=*/false));
    estimator.ObserveExchange(1, kT1, kT2, kT4);
    ASSERT_TRUE(estimator.accuracy_valid());
    const std::int64_t initial_offset = estimator.bounded_offset_us();
    const std::uint64_t initial_rtt = estimator.round_trip_us();
    const std::uint64_t initial_uncertainty = estimator.uncertainty_us();
    ASSERT_EQ(initial_offset, 8'000);
    ASSERT_EQ(initial_rtt, 2'000u);
    ASSERT_GT(initial_uncertainty, 0u);

    estimator.Expire(0);
    estimator.Expire(kT4 - 1);
    EXPECT_TRUE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.bounded_offset_us(), initial_offset);
    EXPECT_EQ(estimator.round_trip_us(), initial_rtt);
    EXPECT_EQ(estimator.uncertainty_us(), initial_uncertainty);

    estimator.Expire(kT4 + Estimator::kExchangeLifetimeUs);
    EXPECT_TRUE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.bounded_offset_us(), initial_offset);
    EXPECT_EQ(estimator.round_trip_us(), initial_rtt);
    EXPECT_GT(estimator.uncertainty_us(), initial_uncertainty);

    estimator.Expire(kT4 + Estimator::kExchangeLifetimeUs + 1);
    EXPECT_FALSE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.bounded_offset_us(), 0);
    EXPECT_EQ(estimator.round_trip_us(), 0u);
    EXPECT_EQ(estimator.uncertainty_us(), 0u);
  }

  // Multiple kept exchanges: Expire promotes a younger higher-RTT exchange
  // once the older minimum-RTT exchange ages out, then clears once all expire.
  {
    Estimator estimator;
    ASSERT_TRUE(estimator.Observe(1, 1'000, 10'000, /*answers_probe=*/false));
    estimator.ObserveExchange(1, 9'800, 1'000, 10'000);
    ASSERT_TRUE(
        estimator.Observe(1, 501'000, 510'000, /*answers_probe=*/false));
    estimator.ObserveExchange(1, 509'000, 501'000, 510'000);
    ASSERT_TRUE(estimator.accuracy_valid());
    ASSERT_EQ(estimator.round_trip_us(), 200u);

    estimator.Expire(10'000 + Estimator::kExchangeLifetimeUs + 1);
    EXPECT_TRUE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.round_trip_us(), 1'000u);
    EXPECT_NE(estimator.bounded_offset_us(), 0);
    EXPECT_GT(estimator.uncertainty_us(), 0u);

    estimator.Expire(510'000 + Estimator::kExchangeLifetimeUs + 1);
    EXPECT_FALSE(estimator.accuracy_valid());
    EXPECT_EQ(estimator.bounded_offset_us(), 0);
    EXPECT_EQ(estimator.round_trip_us(), 0u);
    EXPECT_EQ(estimator.uncertainty_us(), 0u);
  }
}

TEST(ClockOffset, RetainedMinimumRoundTripBoundPropagatesOscillatorDrift) {
  for (const int64_t drift_per_tick : {-10, 10}) {
    Estimator estimator;
    estimator.Observe(1, 1000000, 2000000, /*answers_probe=*/false);
    estimator.ObserveExchange(1, 2000000, 1000000, 2000000);
    for (uint64_t i = 1; i < 100; ++i) {
      const uint64_t sample = 1000000 + i * 10000;
      const int64_t offset = 1000000 + static_cast<int64_t>(i) * drift_per_tick;
      estimator.Observe(1, sample, sample + offset, /*answers_probe=*/false);
      ASSERT_TRUE(estimator.accuracy_valid());
      const auto error = estimator.bounded_offset_us() - offset;
      EXPECT_LE(error, static_cast<int64_t>(estimator.uncertainty_us()));
      EXPECT_GE(error, -static_cast<int64_t>(estimator.uncertainty_us()));
    }
  }
}

// A bridge cadence no finer than the real one: one probe outstanding and at
// most one every 20 ms, States received on a 1 ms grid (the real bridge
// wakes for each), and each exchange completed on the tick after the State
// that echoes it (the real bridge makes that tick at once). The gateway samples
// every 5 ms of its own clock and echoes a probe on the tick after the one that
// received it. Both one-way delays jitter between 0.1 and 3.1 ms, so each
// exchange's RTT differs, and the gateway clock runs 500 ppm fast. Once valid,
// the mapping stays valid on every State for a minute, and its bound always
// holds.
TEST(ClockOffset, BridgeCadenceExchangesKeepTheBoundValidWithoutGaps) {
  constexpr std::uint64_t kBoot = 7;
  // Gateway microseconds per bridge microsecond, and the bridge time of the
  // gateway's clock zero.
  constexpr double kGatewayRate = 1.0005;
  constexpr std::uint64_t kGatewayBootUs = 40'000'000;
  constexpr std::uint64_t kSimulatedUs = 60'000'000;
  std::uint64_t seed = 1;
  const auto delay_us = [&seed] {
    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
    return 100.0 + static_cast<double>((seed >> 33) % 3000);
  };
  const auto bridge_us = [](std::uint64_t gateway_us) {
    return static_cast<double>(kGatewayBootUs) +
           static_cast<double>(gateway_us) / kGatewayRate;
  };

  struct Datagram {
    double arrival_us;       // bridge clock
    std::uint64_t time_us;   // probe: bridge send time; State: gateway sample
    std::uint64_t probe_us;  // State: the echoed probe's send time
  };
  std::deque<Datagram> probes;  // bridge -> gateway
  std::deque<Datagram> states;  // gateway -> bridge
  std::uint64_t gateway_tick_us = 0;
  // The probe the gateway's next State echoes.
  std::uint64_t gateway_probe_us = 0;
  const auto run_gateway_until = [&](std::uint64_t bridge_now_us) {
    for (; bridge_us(gateway_tick_us) <= static_cast<double>(bridge_now_us);
         gateway_tick_us += 5000) {
      const double tick_us = bridge_us(gateway_tick_us);
      const double arrival_us = tick_us + delay_us();
      states.push_back({arrival_us, gateway_tick_us, gateway_probe_us});
      while (!probes.empty() && probes.front().arrival_us <= tick_us) {
        gateway_probe_us = probes.front().time_us;
        probes.pop_front();
      }
    }
  };

  Estimator clock;
  std::uint64_t last_probe_us = 0;
  bool probe_waiting = false;
  bool exchange_pending = false;
  std::uint64_t pending_t1 = 0;
  std::uint64_t pending_t2 = 0;
  std::uint64_t valid_from_us = 0;
  std::uint64_t states_seen = 0;
  std::uint64_t invalid_after_valid = 0;
  std::uint64_t outside_bound = 0;
  for (std::uint64_t now = kGatewayBootUs + 1000;
       now < kGatewayBootUs + kSimulatedUs; now += 1000) {
    if (exchange_pending) {
      clock.ObserveExchange(kBoot, pending_t1, pending_t2, now);
      exchange_pending = false;
      probe_waiting = false;
    }
    if (!probe_waiting &&
        (last_probe_us == 0 || now - last_probe_us >= 20000)) {
      last_probe_us = now;
      probe_waiting = true;
      probes.push_back({static_cast<double>(now) + delay_us(), now, 0});
    }
    run_gateway_until(now);
    while (!states.empty() &&
           states.front().arrival_us <= static_cast<double>(now)) {
      const Datagram state = states.front();
      states.pop_front();
      ASSERT_TRUE(
          clock.Observe(kBoot, state.time_us, now, /*answers_probe=*/false));
      ++states_seen;
      if (probe_waiting && !exchange_pending &&
          state.probe_us == last_probe_us) {
        exchange_pending = true;
        pending_t1 = state.probe_us;
        pending_t2 = state.time_us;
      }
      if (!clock.accuracy_valid()) {
        invalid_after_valid += valid_from_us != 0;
        continue;
      }
      if (valid_from_us == 0) valid_from_us = now;
      const double true_offset_us =
          bridge_us(state.time_us) - static_cast<double>(state.time_us);
      const double error_us =
          static_cast<double>(clock.bounded_offset_us()) - true_offset_us;
      if (std::abs(error_us) > static_cast<double>(clock.uncertainty_us())) {
        ++outside_bound;
      }
    }
  }
  EXPECT_GT(states_seen, 11'900u);
  ASSERT_NE(valid_from_us, 0u);
  EXPECT_LT(valid_from_us, kGatewayBootUs + 100'000);
  EXPECT_EQ(invalid_after_valid, 0u);
  EXPECT_EQ(outside_bound, 0u);
}

// REQ-RT-20
TEST(ClockOffset, ExtremeTimestampsDoNotOverflowSignedArithmetic) {
  Estimator clock;
  const std::uint64_t max_u64 = std::numeric_limits<std::uint64_t>::max();
  const std::uint64_t max_i64 =
      static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
  // Difference > INT64_MAX between receipt_us and sample_time_us, and spread
  // spanning INT64_MIN..INT64_MAX across samples.
  EXPECT_TRUE(clock.Observe(1, 0, max_i64, /*answers_probe=*/false));
  EXPECT_EQ(clock.offset_us(), static_cast<std::int64_t>(max_i64));
  EXPECT_TRUE(clock.Observe(1, 1, 0, /*answers_probe=*/false));
  EXPECT_EQ(clock.offset_us(), -1);
  EXPECT_TRUE(clock.Observe(1, max_u64 / 2, max_u64, /*answers_probe=*/false));
  EXPECT_EQ(clock.offset_us(), std::numeric_limits<std::int64_t>::min());
  EXPECT_GT(clock.spread_us(), max_i64);

  // Two-way exchange with extreme gateway timestamp (t2 near UINT64_MAX):
  // mid = 1500, unsigned modular (mid - t2) = 1500 - (max_u64 - 10) = 1511.
  clock.ObserveExchange(1, /*t1=*/1000, /*t2=*/max_u64 - 10, /*t4=*/2000);
  EXPECT_TRUE(clock.accuracy_valid());
  EXPECT_EQ(clock.round_trip_us(), 1000u);
  EXPECT_EQ(clock.uncertainty_us(), 503u);
  EXPECT_EQ(clock.bounded_offset_us(), 1511);
}

// A corrupt or spoofed far-future sample_time_us within a boot
// (including UINT64_MAX) must be ignored rather than advancing
// last_sample_time_us_ and permanently locking out subsequent valid States or
// poisoning the one-way offset estimate.
// REQ-RT-27
TEST(ClockOffset, FarFutureSampleJumpIsIgnoredWithoutLockingOutLaterSamples) {
  Estimator clock;
  for (std::uint64_t i = 0; i < Estimator::kConvergedSamples; ++i) {
    ASSERT_TRUE(clock.Observe(11, 1'000 + 5'000 * i, 1'000'000 + 5'000 * i,
                              /*answers_probe=*/false));
  }
  const std::uint64_t last_sample =
      1'000 + 5'000 * (Estimator::kConvergedSamples - 1);
  const std::uint64_t last_receipt =
      1'000'000 + 5'000 * (Estimator::kConvergedSamples - 1);
  const std::int64_t offset_before = clock.offset_us();
  const std::size_t window_before = clock.window_count();

  // Far-future jumps (+1 hour, UINT64_MAX, and 1 us past the 1 s margin at
  // zero elapsed bridge time), duplicate UINT64_MAX, and inconsistent jump
  // pairs (+1 h then +5 h, or a frozen corrupt pair separated by >1 s) are all
  // ignored without disturbing state.
  EXPECT_FALSE(clock.Observe(11, last_sample + 3'600'000'000ULL,
                             last_receipt + 5'000, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, last_sample + 18'000'000'000ULL,
                             last_receipt + 10'000, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, std::numeric_limits<std::uint64_t>::max(),
                             last_receipt + 15'000, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, std::numeric_limits<std::uint64_t>::max(),
                             last_receipt + 20'000, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, last_sample + 1'000'001ULL, last_receipt,
                             /*answers_probe=*/false));
  // A frozen corrupt timestamp pair separated by >1 s of bridge time fails the
  // symmetric physical-rate check and must not re-sync.
  EXPECT_FALSE(clock.Observe(11, last_sample + 7'200'000'000ULL,
                             last_receipt + 5'000, /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, last_sample + 7'200'000'001ULL,
                             last_receipt + 2'005'000,
                             /*answers_probe=*/false));
  EXPECT_EQ(clock.ignored_count(), 7u);
  EXPECT_EQ(clock.window_count(), window_before);
  EXPECT_EQ(clock.offset_us(), offset_before);
  EXPECT_EQ(clock.spread_us(), 0u);

  // Subsequent normal samples clear any pending jump candidate and continue to
  // be accepted cleanly; a later corrupt frame matching the old candidate's
  // trajectory is therefore still ignored.
  EXPECT_TRUE(clock.Observe(11, last_sample + 5'000, last_receipt + 5'000,
                            /*answers_probe=*/false));
  EXPECT_FALSE(clock.Observe(11, last_sample + 7'200'005'001ULL,
                             last_receipt + 2'010'000,
                             /*answers_probe=*/false));
  EXPECT_TRUE(clock.Observe(11, last_sample + 10'000, last_receipt + 10'000,
                            /*answers_probe=*/false));
  EXPECT_EQ(clock.ignored_count(), 8u);
  EXPECT_EQ(clock.window_count(), window_before + 2);
  EXPECT_EQ(clock.offset_us(), offset_before);
}

// Against delayed buffered frames after a long (>500 s) outage:
// a packet delayed past the 1 s jump margin must never pull the prompt anchor
// backward and lock out the live frame immediately behind it, while sustained
// bridge-fast oscillator drift refreshes the anchor over normal streaming so
// the drift allowance never grows unboundedly.
// REQ-RT-27
TEST(ClockOffset, DelayedFrameAfterLongOutageDoesNotLockOutLiveSamples) {
  // 1. 1000 s outage + 1.5 s delayed buffered packet + live frame 5 ms later.
  // Because 1000 s / 500 (2 s) > 1.5 s, a naive anchor-retreat check would
  // pull the anchor back to the delayed packet and reject live frames for
  // ~250 s. Instead, the live frame is accepted on frame 1 (zero frames lost).
  {
    Estimator clock;
    ASSERT_TRUE(
        clock.Observe(1, 1'000'000, 1'000'000, /*answers_probe=*/false));
    ASSERT_TRUE(clock.Observe(1, 1'000'000 + 999'500'000ULL,
                              1'000'000 + 1'001'000'000ULL,
                              /*answers_probe=*/false));
    EXPECT_TRUE(clock.Observe(1, 1'000'000 + 1'001'005'000ULL,
                              1'000'000 + 1'001'005'000ULL,
                              /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 0u);
    // Anchor advanced to the live frame, so 1 us past the 1 s margin is
    // rejected immediately.
    EXPECT_FALSE(clock.Observe(1, 1'000'000 + 1'002'005'001ULL,
                               1'000'000 + 1'001'005'000ULL,
                               /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 1u);
  }

  // 2. One hour of steady 200 Hz streaming with bridge 1000 ppm fast (every
  // frame slower than the first by increasing drift): every valid frame is
  // accepted, and the anchor refreshes periodically so a corrupt +1.5 s jump
  // after an hour is still rejected rather than accepted inside a huge drift
  // cone.
  {
    Estimator clock;
    constexpr std::uint64_t kSteps = 720'000;  // 1 hour at 5 ms
    for (std::uint64_t i = 0; i <= kSteps; ++i) {
      ASSERT_TRUE(clock.Observe(2, 1'000'000 + 5'000 * i,
                                10'000'000 + 5'005 * i,
                                /*answers_probe=*/false));
    }
    const std::uint64_t last_sample = 1'000'000 + 5'000 * kSteps;
    const std::uint64_t last_receipt = 10'000'000 + 5'005 * kSteps;
    EXPECT_FALSE(clock.Observe(2, last_sample + 1'500'000, last_receipt + 5'005,
                               /*answers_probe=*/false));
    EXPECT_TRUE(clock.Observe(2, last_sample + 5'000, last_receipt + 5'005,
                              /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 1u);
  }
}

// Against a SIGSTOP / startup stall + SO_RCVBUF tail-drop on an
// unseen boot (e.g. a mid-boot bridge restart): draining stale buffered frames
// leaves the initial anchor behind live time, so the first live frame is held
// as a jump candidate and the second live frame (5 ms later, consistent at
// physical clock rate) immediately re-syncs the anchor and resumes acceptance.
// REQ-RT-27
TEST(ClockOffset, UnseenBootStallTailDropRecoversOnTwoConsistentLiveFrames) {
  {
    Estimator clock;
    // Unseen boot: bridge stalled 3 s while SO_RCVBUF buffered 10.000 s ..
    // 11.000 s and tail-dropped 11.005 s .. 12.995 s.
    ASSERT_TRUE(
        clock.Observe(9, 10'000'000, 13'000'000, /*answers_probe=*/false));
    for (std::uint64_t i = 1; i <= Estimator::kWindowSamples; ++i) {
      ASSERT_TRUE(clock.Observe(9, 10'000'000 + 5'000 * i, 13'001'000,
                                /*answers_probe=*/false));
    }
    ASSERT_TRUE(clock.converged());
    const std::int64_t stale_offset = clock.offset_us();
    ASSERT_EQ(stale_offset, 2'001'000);

    // Live frame 1 (2.005 s ahead of the stale anchor): held as jump candidate
    // without disturbing the window or offset.
    EXPECT_FALSE(
        clock.Observe(9, 13'005'000, 13'005'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 1u);
    EXPECT_EQ(clock.offset_us(), stale_offset);

    // A reordered stale duplicate does not disturb the pending candidate.
    EXPECT_FALSE(
        clock.Observe(9, 10'995'000, 13'006'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 2u);

    // Live frame 2 (5 ms later, consistent with live frame 1 at physical clock
    // rate): re-syncs the anchor and is accepted immediately, snapping
    // offset_us_ to 0 while stale delays age out of spread_us_.
    EXPECT_TRUE(
        clock.Observe(9, 13'010'000, 13'010'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 2u);
    EXPECT_TRUE(clock.converged());
    EXPECT_EQ(clock.offset_us(), 0);
    EXPECT_GT(clock.spread_us(), 2'000'000u);

    // After a full window of live frames, stale buffered delays age out cleanly
    // and a single corrupt jump is still rejected without locking out live
    // time.
    for (std::uint64_t i = 1; i <= Estimator::kWindowSamples; ++i) {
      ASSERT_TRUE(clock.Observe(9, 13'010'000 + 5'000 * i,
                                13'010'000 + 5'000 * i,
                                /*answers_probe=*/false));
    }
    EXPECT_EQ(clock.offset_us(), 0);
    EXPECT_EQ(clock.spread_us(), 0u);
    const std::uint64_t live = 13'010'000 + 5'000 * Estimator::kWindowSamples;
    EXPECT_FALSE(
        clock.Observe(9, live + 1'000'001, live, /*answers_probe=*/false));
    EXPECT_TRUE(
        clock.Observe(9, live + 5'000, live + 5'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 3u);
  }

  // A backward bridge receipt must not confirm a pending jump candidate.
  {
    Estimator clock;
    ASSERT_TRUE(
        clock.Observe(10, 10'000'000, 13'000'000, /*answers_probe=*/false));
    ASSERT_TRUE(
        clock.Observe(10, 11'000'000, 13'001'000, /*answers_probe=*/false));
    EXPECT_FALSE(
        clock.Observe(10, 13'005'000, 13'005'000, /*answers_probe=*/false));
    EXPECT_FALSE(
        clock.Observe(10, 13'010'000, 13'004'000, /*answers_probe=*/false));
    EXPECT_TRUE(
        clock.Observe(10, 13'015'000, 13'015'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 2u);
  }
}

// Boundary cases of the ordering gate: exact 1 s jitter margin, burst catch-up
// after delayed buffered frames (including UDP tail-drop after a multi-second
// pause), long outages with up to 1000 ppm relative oscillator drift in either
// direction, backward bridge clock without underflow, and arbitrary starting
// sample_time_us on a new boot.
// REQ-RT-27
TEST(ClockOffset, JumpGuardAcceptsOutagesJitterAndNewBootWhileEnforcingBound) {
  // 1. Exact boundary at receipt_delta == 0 and burst jitter catch-up.
  {
    Estimator clock;
    // Frame 0 delayed by 400 ms; Frame 1 arrives promptly in the same Tick.
    ASSERT_TRUE(
        clock.Observe(1, 1'000'000, 2'400'000, /*answers_probe=*/false));
    EXPECT_TRUE(
        clock.Observe(1, 1'400'000, 2'400'000, /*answers_probe=*/false));
    // Exact 1 s margin above the prompt anchor is accepted; 1 us past is not.
    EXPECT_FALSE(
        clock.Observe(1, 2'400'001, 2'400'000, /*answers_probe=*/false));
    EXPECT_TRUE(
        clock.Observe(1, 2'400'000, 2'400'000, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 1u);
  }

  // 2. Multi-second pause with 200 buffered stale frames followed by a live
  // frame (UDP tail-drop): delayed frames must not pull the anchor back and
  // lock out the live frame behind them.
  {
    Estimator clock;
    ASSERT_TRUE(
        clock.Observe(2, 1'000'000, 1'000'000, /*answers_probe=*/false));
    // 200 delayed frames drained at t = 3.5 s carrying s = 1.005 s .. 2.000 s.
    for (std::uint64_t i = 1; i <= Estimator::kWindowSamples; ++i) {
      ASSERT_TRUE(clock.Observe(2, 1'000'000 + 5'000 * i, 3'500'000,
                                /*answers_probe=*/false));
    }
    // Live frame arrives at t = 3.505 s with s = 3.505 s (+1.505 s ahead of
    // the last buffered frame, but matching the pre-pause anchor).
    EXPECT_TRUE(
        clock.Observe(2, 3'505'000, 3'505'000, /*answers_probe=*/false));
    // Once back at live time, 1 us past the 1 s margin is still rejected.
    EXPECT_FALSE(clock.Observe(2, 3'505'000 + 1'000'001, 3'505'000,
                               /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 1u);
  }

  // 3. Long link outages (10 s and 1 hour) with 1000 ppm relative oscillator
  // drift in either direction, plus exact bound check at 10 s (drift = 20 ms).
  {
    Estimator clock;
    ASSERT_TRUE(
        clock.Observe(3, 1'000'000, 10'000'000, /*answers_probe=*/false));
    // 10 s outage: max allowed = 10 s + 20 ms (2000 ppm) + 1 s = 11.020 s.
    EXPECT_FALSE(clock.Observe(3, 1'000'000 + 11'020'001, 20'000'000,
                               /*answers_probe=*/false));
    // Gateway 1000 ppm fast across 10 s (+10 ms): accepted.
    EXPECT_TRUE(clock.Observe(3, 1'000'000 + 10'010'000, 20'000'000,
                              /*answers_probe=*/false));
    // 1-hour outage with gateway 1000 ppm fast (+3.6 s): accepted.
    EXPECT_TRUE(clock.Observe(3, 11'010'000 + 3'603'600'000ULL,
                              20'000'000 + 3'600'000'000ULL,
                              /*answers_probe=*/false));
    // 1-hour outage with bridge 1000 ppm fast (-3.6 s): accepted without
    // retreating the anchor on one frame (a far-future jump outside the 1-hour
    // drift cone is still rejected immediately, and once 1 s of live frames
    // refreshes the anchor a +1.5 s jump is rejected again).
    const std::uint64_t s2 = 11'010'000 + 3'603'600'000ULL + 3'596'400'000ULL;
    const std::uint64_t r2 = 20'000'000 + 7'200'000'000ULL;
    EXPECT_TRUE(clock.Observe(3, s2, r2, /*answers_probe=*/false));
    EXPECT_FALSE(
        clock.Observe(3, s2 + 15'000'000, r2 + 5'000, /*answers_probe=*/false));
    constexpr std::uint64_t kRefreshSteps = 201;
    for (std::uint64_t i = 1; i <= kRefreshSteps; ++i) {
      ASSERT_TRUE(clock.Observe(3, s2 + 5'000 * i, r2 + 5'005 * i,
                                /*answers_probe=*/false));
    }
    const std::uint64_t s3 = s2 + 5'000 * kRefreshSteps;
    const std::uint64_t r3 = r2 + 5'005 * kRefreshSteps;
    EXPECT_FALSE(
        clock.Observe(3, s3 + 1'500'000, r3 + 5'005, /*answers_probe=*/false));
    EXPECT_EQ(clock.ignored_count(), 3u);
  }

  // 4. Backward bridge receipt_us must not underflow into a huge allowance,
  // and a new boot resets the baseline for arbitrary starting sample_time_us.
  {
    Estimator clock;
    ASSERT_TRUE(clock.Observe(4, 5'000, 10'000'000, /*answers_probe=*/false));
    EXPECT_FALSE(clock.Observe(4, 5'000 + 1'000'001, 1'000'000,
                               /*answers_probe=*/false));
    EXPECT_TRUE(clock.Observe(4, 10'000, 1'000'000, /*answers_probe=*/false));
    // New boot may jump far higher or far lower than the previous boot.
    EXPECT_TRUE(clock.Observe(5, 900'000'000'000ULL, 10'005'000,
                              /*answers_probe=*/true));
    EXPECT_TRUE(clock.Observe(6, 0, 10'010'000, /*answers_probe=*/true));
    EXPECT_FALSE(
        clock.Observe(6, 1'000'001, 10'010'000, /*answers_probe=*/false));
    EXPECT_TRUE(clock.Observe(6, 5'000, 10'015'000, /*answers_probe=*/false));
  }
}

// Seeded property test of the ordering gate (AGENTS.md verification #2): drives
// ClockOffsetEstimator::Observe through a randomized physical model (5/10/20 ms
// gateway periods, +-1000 ppm relative clock drift, FIFO socket buffers of
// 64..4000 frames with tail-drop, unseen-boot stalls, bridge stalls, link
// outages from 10 ms to ~3 h, held bursts, stall-then-dead-link, overloaded
// bridge reading slower than arrival, and single corrupt frames across all 6
// fault shapes).
// Property A (no corruption): never refuses two legitimate frames in a row.
// Property B (single corrupt frame during streaming): every injection recovers
// and worst lockout stays within the derived bound (~1.032 s).
// REQ-RT-27
TEST(
    ClockOffset,
    RandomizedPhysicalModelNeverRefusesTwoLegitFramesInARowAndBoundsCorruptLockout) {
  constexpr std::array<std::uint64_t, 4> kPeriods = {5'000, 5'000, 10'000,
                                                     20'000};
  constexpr std::uint64_t kMaxPeriodUs = kPeriods.back();
  constexpr std::uint64_t kMinDeliveryJitterUs = 50;
  constexpr std::uint64_t kMaxDeliveryJitterUs = 2'000;
  constexpr std::uint64_t kMaxModelDriftPpm = 1'000;
  // Derived Property B lockout ceiling for a single corrupt frame injected
  // during steady streaming:
  //   - kMaxSampleJumpMarginUs (1,000,000 us): maximum jump accepted directly
  //     above the prompt anchor before the gate rejects it.
  //   - kMaxPeriodUs (20,000 us): up to one gateway tick after real gateway
  //     time catches up before the next legitimate sample strictly exceeds the
  //     accepted corrupt timestamp.
  //   - 2 * kMaxDeliveryJitterUs (4,000 us): corrupt-frame delivery jitter
  //     widening receipt_delta plus recovering-frame delivery jitter widening
  //     measured lockout.
  //   - Drift overhead (<= 8,120 us): under steady -1000 ppm (bridge fast),
  //     the prompt anchor refreshes every kAnchorRefreshUs (1 s), so at
  //     injection receipt_delta is at most 2 * kAnchorRefreshUs +
  //     2 * kMaxPeriodUs (~2.04 s); the gate's 2000 ppm drift allowance
  //     (~4.08 ms), the gateway's 1000 ppm lag since the anchor (~2.04 ms),
  //     and its 1000 ppm lag while catching up across the 1 s margin (~1.0 ms
  //     plus 1 ms for integer rounding and 1/(1 - 1e-3)) sum to 8.12 ms.
  // Theoretical ceiling is ~1.032 s (single-margin + period + jitter + 1 s
  // drift is ~1.025 s; measured worst across the 40-boot suite is ~1.021 s).
  constexpr std::uint64_t kMaxAnchorAgeUs =
      2 * Estimator::kAnchorRefreshUs + 2 * kMaxPeriodUs;
  constexpr std::uint64_t kMaxDriftOverheadUs =
      kMaxAnchorAgeUs / Estimator::kMaxClockDriftDivisor +
      (kMaxAnchorAgeUs + Estimator::kMaxSampleJumpMarginUs) *
          kMaxModelDriftPpm / 1'000'000 +
      1'000;
  constexpr std::uint64_t kMaxCorruptLockoutUs =
      Estimator::kMaxSampleJumpMarginUs + kMaxPeriodUs +
      2 * kMaxDeliveryJitterUs + kMaxDriftOverheadUs;

  struct Frame {
    std::uint64_t sample_us;
    bool corrupt;
  };
  struct RunStats {
    std::uint64_t legit = 0;
    std::uint64_t max_refused_run = 0;
    std::uint64_t worst_lockout_us = 0;
    std::uint64_t unrecovered = 0;
    std::array<std::uint64_t, 6> corrupt_shapes{};
  };

  const auto run_boot = [&](std::uint64_t seed, bool inject_corrupt,
                            int events) -> RunStats {
    RunStats stats;
    Estimator est;
    std::mt19937_64 rng{seed};
    const auto uniform = [&](std::uint64_t lo, std::uint64_t hi) {
      return std::uniform_int_distribution<std::uint64_t>{lo, hi}(rng);
    };

    const std::uint64_t boot =
        uniform(1, std::numeric_limits<std::uint64_t>::max() - 1);
    const double drift =
        (static_cast<double>(uniform(0, 2 * kMaxModelDriftPpm)) -
         static_cast<double>(kMaxModelDriftPpm)) *
        1e-6;
    const std::uint64_t g0 = uniform(0, 1) != 0
                                 ? uniform(0, 5'000'000)
                                 : uniform(0, 4'000'000'000'000ULL);
    constexpr std::array<std::size_t, 4> kCaps = {64, 200, 1000, 4000};
    const std::uint64_t period =
        kPeriods[static_cast<std::size_t>(uniform(0, kPeriods.size() - 1))];
    const std::size_t cap =
        kCaps[static_cast<std::size_t>(uniform(0, kCaps.size() - 1))];
    const auto gclock = [&](std::uint64_t bridge_t) {
      const auto drift_us =
          static_cast<std::int64_t>(static_cast<double>(bridge_t) * drift);
      return drift_us >= 0
                 ? g0 + bridge_t + static_cast<std::uint64_t>(drift_us)
                 : g0 + bridge_t - static_cast<std::uint64_t>(-drift_us);
    };

    std::uint64_t t = uniform(1'000'000, 50'000'000);
    std::uint64_t refused_run = 0;
    std::uint64_t last_receipt_us = 0;
    bool lockout_active = false;
    std::uint64_t lockout_from_us = 0;

    const auto deliver = [&](const Frame& frame, std::uint64_t receipt_us) {
      receipt_us = std::max(receipt_us, last_receipt_us + 1);
      last_receipt_us = receipt_us;
      const bool accepted = est.Observe(boot, frame.sample_us, receipt_us,
                                        /*answers_probe=*/false);
      if (frame.corrupt) return;
      ++stats.legit;
      if (!inject_corrupt) {
        if (!accepted) {
          ++refused_run;
          stats.max_refused_run = std::max(stats.max_refused_run, refused_run);
        } else {
          refused_run = 0;
        }
      } else if (lockout_active && accepted) {
        const std::uint64_t lockout_us =
            receipt_us > lockout_from_us ? receipt_us - lockout_from_us : 0;
        stats.worst_lockout_us = std::max(stats.worst_lockout_us, lockout_us);
        lockout_active = false;
      }
    };

    const auto stream = [&](std::uint64_t dur_us) {
      const std::uint64_t end = t + dur_us;
      for (; t < end; t += period) {
        deliver({gclock(t), false},
                t + uniform(kMinDeliveryJitterUs, kMaxDeliveryJitterUs));
      }
    };

    // Models a FIFO socket buffer of capacity `cap` filling during a stall and
    // tail-dropping subsequent frames without iterating over dropped ticks.
    const auto buffer_stall = [&](std::uint64_t dur_us) {
      std::deque<Frame> queue;
      const std::uint64_t ticks = (dur_us + period - 1) / period;
      const std::uint64_t buffered =
          std::min<std::uint64_t>(ticks, static_cast<std::uint64_t>(cap));
      for (std::uint64_t i = 0; i < buffered; ++i) {
        queue.push_back({gclock(t + i * period), false});
      }
      t += ticks * period;
      return queue;
    };

    const auto drain = [&](const auto& frames) {
      std::uint64_t r = t;
      for (const Frame& frame : frames) {
        r += uniform(5, 40);
        deliver(frame, r);
      }
    };

    if (uniform(0, 2) == 0) {
      // Unseen-boot stall: first frames drained late, tail dropped.
      drain(buffer_stall(uniform(10'000, 30'000'000)));
    }
    stream(uniform(100'000, 3'000'000));

    for (int e = 0; e < events; ++e) {
      std::uint64_t kind = uniform(0, inject_corrupt ? 5 : 4);
      if (!inject_corrupt && kind == 4) kind = 5;
      // Log-uniform durations from 10 ms to ~2.8 h (~10,000 s).
      const auto dur = static_cast<std::uint64_t>(
          10'000.0 * std::pow(1'000'000.0,
                              static_cast<double>(uniform(0, 1000)) / 1000.0));
      if (kind == 0) {
        // Bridge stall: buffer fills, tail-drop, drain at once.
        drain(buffer_stall(dur));
      } else if (kind == 1) {
        // Link outage: frames lost.
        t += dur - dur % period;
      } else if (kind == 2) {
        // Held burst: path holds every frame, then delivers at once.
        std::vector<Frame> held;
        const std::uint64_t end = t + std::min<std::uint64_t>(dur, 30'000'000);
        for (; t < end; t += period) held.push_back({gclock(t), false});
        drain(held);
      } else if (kind == 3) {
        // Stall followed by a dead link before the buffered frames drain.
        const std::deque<Frame> queue =
            buffer_stall(std::min<std::uint64_t>(dur, 20'000'000));
        t += uniform(0, 5'000'000);
        drain(queue);
      } else if (kind == 5) {
        // Overloaded bridge: reads slower than frames arrive while buffer stays
        // full, then load ends and remaining frames drain at once.
        std::deque<Frame> queue = buffer_stall(uniform(1'000'000, 8'000'000));
        const std::uint64_t gap = period + uniform(0, 2 * period);
        const std::uint64_t end = t + std::min<std::uint64_t>(dur, 60'000'000);
        std::uint64_t next_read = t;
        for (; t < end; t += period) {
          if (queue.size() < cap) queue.push_back({gclock(t), false});
          while (!queue.empty() && next_read <= t) {
            deliver(queue.front(), next_read);
            queue.pop_front();
            next_read += gap;
          }
        }
        drain(queue);
      } else {
        // Single corrupt frame covering all 6 fault shapes.
        const std::uint64_t now_s = gclock(t);
        const std::uint64_t shape = uniform(0, 5);
        ++stats.corrupt_shapes[static_cast<std::size_t>(shape)];
        std::uint64_t corrupt_s = 0;
        switch (shape) {
          case 0:
            corrupt_s = now_s + uniform(1, 900'000);
            break;
          case 1:
            corrupt_s = now_s + uniform(900'000, 1'100'000);
            break;
          case 2:
            corrupt_s = now_s + uniform(1'100'000, 3'600'000'000ULL);
            break;
          case 3:
            corrupt_s = std::numeric_limits<std::uint64_t>::max();
            break;
          case 4:
            corrupt_s = now_s | (std::uint64_t{1} << uniform(20, 63));
            break;
          default:
            corrupt_s = now_s > 5'000'000 ? now_s - uniform(1, 5'000'000) : 0;
            break;
        }
        lockout_active = true;
        lockout_from_us = t;
        deliver({corrupt_s, true},
                t + uniform(kMinDeliveryJitterUs, kMaxDeliveryJitterUs));
        t += period;
      }

      stream(inject_corrupt ? uniform(5'000'000, 20'000'000)
                            : uniform(20'000, 5'000'000));
      if (inject_corrupt && lockout_active) {
        ++stats.unrecovered;
        lockout_active = false;
      }
    }
    return stats;
  };

  constexpr std::uint64_t kBoots = 40;
  constexpr int kEventsPerBoot = 15;
  std::uint64_t total_legit_a = 0;
  std::uint64_t worst_refused_run = 0;
  std::uint64_t worst_lockout_us = 0;
  std::uint64_t total_unrecovered = 0;
  std::array<std::uint64_t, 6> shape_counts{};

  for (std::uint64_t seed = 1; seed <= kBoots; ++seed) {
    const RunStats prop_a =
        run_boot(seed, /*inject_corrupt=*/false, kEventsPerBoot);
    total_legit_a += prop_a.legit;
    worst_refused_run = std::max(worst_refused_run, prop_a.max_refused_run);
    EXPECT_LE(prop_a.max_refused_run, 1u) << "seed " << seed;

    const RunStats prop_b =
        run_boot(seed + 1'000'000, /*inject_corrupt=*/true, kEventsPerBoot);
    worst_lockout_us = std::max(worst_lockout_us, prop_b.worst_lockout_us);
    total_unrecovered += prop_b.unrecovered;
    for (std::size_t i = 0; i < shape_counts.size(); ++i) {
      shape_counts[i] += prop_b.corrupt_shapes[i];
    }
    EXPECT_EQ(prop_b.unrecovered, 0u) << "seed " << seed;
    EXPECT_LE(prop_b.worst_lockout_us, kMaxCorruptLockoutUs) << "seed " << seed;
  }

  EXPECT_GT(total_legit_a, 0u);
  EXPECT_LE(worst_refused_run, 1u);
  EXPECT_EQ(total_unrecovered, 0u);
  EXPECT_LE(worst_lockout_us, kMaxCorruptLockoutUs);
  for (std::size_t i = 0; i < shape_counts.size(); ++i) {
    EXPECT_GT(shape_counts[i], 0u) << "corrupt fault shape " << i;
  }
}

// REQ-OPS-20: probes discarded because round-trip time exceeds
// kExchangeLifetimeUs (1 s) are counted cumulatively in rtt_rejected_count(),
// while wrong-boot, zero-t1, non-causal, and boundary-RTT probes are not.
TEST(ClockOffset, CountsProbesRejectedForExcessiveRoundTripTime) {
  Estimator clock;
  EXPECT_EQ(clock.rtt_rejected_count(), 0u);
  ASSERT_TRUE(clock.Observe(3, kGatewayStartUs, kBridgeStartUs + 500,
                            /*answers_probe=*/false));

  // Wrong boot, zero t1, and non-causal (t4 < t1) return before RTT check.
  clock.ObserveExchange(/*boot_id=*/99, kBridgeStartUs, kGatewayStartUs,
                        kBridgeStartUs + Estimator::kExchangeLifetimeUs + 1);
  clock.ObserveExchange(/*boot_id=*/3, /*t1=*/0, kGatewayStartUs,
                        Estimator::kExchangeLifetimeUs + 5);
  clock.ObserveExchange(/*boot_id=*/3, kBridgeStartUs + 1000, kGatewayStartUs,
                        kBridgeStartUs + 999);
  EXPECT_EQ(clock.rtt_rejected_count(), 0u);
  EXPECT_FALSE(clock.accuracy_valid());

  // Exact 1 s boundary RTT is accepted and not counted as rejected.
  clock.ObserveExchange(/*boot_id=*/3, kBridgeStartUs, kGatewayStartUs,
                        kBridgeStartUs + Estimator::kExchangeLifetimeUs);
  EXPECT_EQ(clock.rtt_rejected_count(), 0u);
  EXPECT_TRUE(clock.accuracy_valid());

  // RTT > 1 s (by 1 us, and far over 1 s) is rejected and counted.
  clock.ObserveExchange(/*boot_id=*/3, kBridgeStartUs, kGatewayStartUs,
                        kBridgeStartUs + Estimator::kExchangeLifetimeUs + 1);
  EXPECT_EQ(clock.rtt_rejected_count(), 1u);
  clock.ObserveExchange(/*boot_id=*/3, kBridgeStartUs, kGatewayStartUs,
                        kBridgeStartUs + 2 * Estimator::kExchangeLifetimeUs);
  EXPECT_EQ(clock.rtt_rejected_count(), 2u);

  // Counter persists cumulatively across a gateway boot reset.
  ASSERT_TRUE(clock.Observe(4, kGatewayStartUs, kBridgeStartUs + 5'000'000,
                            /*answers_probe=*/true));
  EXPECT_EQ(clock.rtt_rejected_count(), 2u);
  clock.ObserveExchange(
      /*boot_id=*/4, kBridgeStartUs + 5'000'000, kGatewayStartUs,
      kBridgeStartUs + 5'000'000 + Estimator::kExchangeLifetimeUs + 1);
  EXPECT_EQ(clock.rtt_rejected_count(), 3u);
  EXPECT_FALSE(clock.accuracy_valid());
}

}  // namespace
}  // namespace talos::hardware
