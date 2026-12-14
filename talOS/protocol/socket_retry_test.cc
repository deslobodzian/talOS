#include "socket_retry.h"

#include <cerrno>
#include <cstdint>

#include "gtest/gtest.h"

namespace talos::protocol {
namespace {

constexpr uint64_t kStartUs = 1'000'000;

// REQ-RT-22: An outage ends only after a reopened socket both sends and
// receives a valid datagram; once recovered, a subsequent loss retries
// immediately instead of waiting out kPeriodUs.
TEST(SocketRetryTest, OutageEndsAfterSendAndReceiveResettingRetryThrottle) {
  SocketRetry retry;
  retry.MarkOpen();
  EXPECT_TRUE(retry.open());
  EXPECT_FALSE(retry.in_outage());

  int lost_calls = 0;
  bool first_loss_seen = false;
  EXPECT_EQ(retry.ObserveSend(kStartUs, UdpStatus::kSocketError, EPIPE,
                              [&](bool first_loss) {
                                ++lost_calls;
                                first_loss_seen = first_loss;
                              }),
            SocketRetry::SendEvent::kLost);
  EXPECT_EQ(lost_calls, 1);
  EXPECT_TRUE(first_loss_seen);
  EXPECT_FALSE(retry.open());
  EXPECT_TRUE(retry.replacing());
  EXPECT_TRUE(retry.in_outage());
  EXPECT_EQ(retry.NextAttemptUs(kStartUs), kStartUs);

  int opened_hooks = 0;
  const uint64_t reopen_us = kStartUs + 1'000;
  EXPECT_EQ(retry.Poll(
                reopen_us, [] { return true; }, [&] { ++opened_hooks; }),
            SocketRetry::Event::kReplaced);
  EXPECT_EQ(opened_hooks, 1);
  EXPECT_EQ(retry.reopens(), 1u);
  EXPECT_EQ(retry.reopen_attempts(), 1u);
  EXPECT_TRUE(retry.in_outage());

  // Receiving before sending does not end the outage.
  EXPECT_FALSE(retry.ReceiveSucceeded());
  EXPECT_TRUE(retry.in_outage());

  // Sending then receiving ends the outage and resets the throttle.
  EXPECT_EQ(retry.ObserveSend(reopen_us, UdpStatus::kOk, 0),
            SocketRetry::SendEvent::kNone);
  EXPECT_TRUE(retry.ReceiveSucceeded());
  EXPECT_FALSE(retry.in_outage());

  // A second loss 20 ms later (< kPeriodUs) retries immediately.
  const uint64_t second_loss_us = reopen_us + 20'000;
  EXPECT_EQ(retry.ObserveSend(second_loss_us, UdpStatus::kSocketError, EPIPE),
            SocketRetry::SendEvent::kLost);
  EXPECT_EQ(retry.NextAttemptUs(second_loss_us), second_loss_us);
  EXPECT_EQ(retry.Poll(second_loss_us + 1'000, [] { return true; }),
            SocketRetry::Event::kReplaced);
  EXPECT_EQ(retry.reopens(), 2u);
}

// REQ-RT-22: Repeated permanent errors without outage recovery stay throttled
// to kPeriodUs and suppress duplicate first-loss notifications.
TEST(SocketRetryTest, RepeatedPermanentReceiveErrorsStayThrottledInOneOutage) {
  SocketRetry retry;
  retry.MarkOpen();
  int first_losses = 0;
  int total_losses = 0;
  for (uint64_t now_us = kStartUs; now_us < kStartUs + 1'000'000;
       now_us += 1'000) {
    retry.Poll(now_us, [] { return true; });
    retry.ObserveSend(now_us, UdpStatus::kOk, 0);
    retry.ReceiveFailed(now_us, ENETUNREACH, [&](bool first_loss) {
      ++total_losses;
      if (first_loss) ++first_losses;
    });
  }
  EXPECT_EQ(first_losses, 1);
  // Initial loss at +0 ms plus 10 reopens at +1, +101, ..., +901 ms.
  EXPECT_EQ(total_losses, 11);
  EXPECT_EQ(retry.reopen_attempts(), 10u);
  EXPECT_EQ(retry.reopens(), 10u);
  EXPECT_EQ(retry.recv_failures(), 11u);
}

// REQ-RT-22, REQ-OPS-25: Deferred initial open retries Open() (not Reopen())
// every kPeriodUs without incrementing reopens().
TEST(SocketRetryTest,
     DeferredInitialOpenRetriesOnCadenceWithoutCountingReopen) {
  SocketRetry retry;
  retry.MarkDeferredOpen();
  EXPECT_FALSE(retry.open());
  EXPECT_FALSE(retry.replacing());
  EXPECT_TRUE(retry.in_outage());
  EXPECT_EQ(retry.NextAttemptUs(kStartUs), kStartUs);

  EXPECT_EQ(retry.Poll(kStartUs, [] { return false; }),
            SocketRetry::Event::kFailed);
  EXPECT_EQ(retry.reopen_attempts(), 1u);
  EXPECT_EQ(retry.reopens(), 0u);
  EXPECT_EQ(retry.NextAttemptUs(kStartUs + 1'000),
            kStartUs + SocketRetry::kPeriodUs);

  EXPECT_EQ(
      retry.Poll(kStartUs + SocketRetry::kPeriodUs - 1, [] { return true; }),
      SocketRetry::Event::kNone);
  EXPECT_EQ(retry.Poll(kStartUs + SocketRetry::kPeriodUs, [] { return true; }),
            SocketRetry::Event::kOpened);
  EXPECT_TRUE(retry.open());
  EXPECT_EQ(retry.reopen_attempts(), 2u);
  EXPECT_EQ(retry.reopens(), 0u);
  EXPECT_TRUE(retry.in_outage());
}

// REQ-OPS-28: ObserveSend counts kInvalidArgument and kDecodeError in
// encode_or_arg_errors() instead of silently returning kNone without
// observability, while keeping the socket open and leaving send_failures()
// untouched.
TEST(SocketRetryTest, ObserveSendCountsInvalidArgumentAndDecodeErrors) {
  SocketRetry retry;
  retry.MarkOpen();
  EXPECT_EQ(retry.encode_or_arg_errors(), 0u);

  int lost_calls = 0;
  const auto on_lost = [&](bool) { ++lost_calls; };

  EXPECT_EQ(
      retry.ObserveSend(kStartUs, UdpStatus::kInvalidArgument, 0, on_lost),
      SocketRetry::SendEvent::kNone);
  EXPECT_EQ(retry.encode_or_arg_errors(), 1u);

  EXPECT_EQ(
      retry.ObserveSend(kStartUs + 1'000, UdpStatus::kDecodeError, 0, on_lost),
      SocketRetry::SendEvent::kNone);
  EXPECT_EQ(retry.encode_or_arg_errors(), 2u);

  EXPECT_TRUE(retry.open());
  EXPECT_FALSE(retry.in_outage());
  EXPECT_EQ(lost_calls, 0);
  EXPECT_EQ(retry.send_failures(), 0u);

  // Normal outcomes and socket errors do not increment encode_or_arg_errors().
  EXPECT_EQ(retry.ObserveSend(kStartUs + 2'000, UdpStatus::kOk, 0, on_lost),
            SocketRetry::SendEvent::kNone);
  EXPECT_EQ(
      retry.ObserveSend(kStartUs + 3'000, UdpStatus::kWouldBlock, 0, on_lost),
      SocketRetry::SendEvent::kWouldBlock);
  EXPECT_EQ(retry.ObserveSend(kStartUs + 4'000, UdpStatus::kSocketError,
                              ECONNREFUSED, on_lost),
            SocketRetry::SendEvent::kFailing);
  EXPECT_EQ(retry.encode_or_arg_errors(), 2u);
  EXPECT_EQ(retry.send_failures(), 1u);
}

}  // namespace
}  // namespace talos::protocol
