#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef NOGDI
#define NOGDI
#endif
#include <winsock2.h>
#ifdef ERROR
#undef ERROR
#endif
#else
#include <sys/select.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <exception>
#include <limits>
#include <stdexcept>

#include "talOS/bridge/node.h"
#include "talOS/bridge/node_internal.h"
#include "talOS/events/os/poller.h"
#include "talOS/process/process.h"

namespace talos::hardware {

void HardwareNode::Tick(uint64_t now_us) {
  impl_->TickWithBudget(*this, now_us, kReceiveBudget);
}

void HardwareNode::Impl::TickWithBudget(HardwareNode& node, uint64_t now_us,
                                        int receive_budget) {
  tick_datagrams_ = 0;
  tick_requests_ = 0;

  // 1. Reopen lost UDP socket, exchange clock probes, and receive gateway
  // datagrams up to `receive_budget`.
  ReceiveGatewayDatagrams(node, now_us, receive_budget);

  // Refresh link readiness before evaluating owner silence in case no State
  // arrived and the last accepted State has gone stale.
  UpdateLinkReady(now_us);

  // 2 & 3. Read subsystem requests, neutralize timed-out owners, and publish
  // the unified command when changed or due for heartbeat.
  MergeAndPublishCommands(now_us);
  DrainTuningCommands(now_us);

  // 4. Expire stale clock exchanges and publish /hw/status when due.
  PublishStatusIfDue(node, now_us);
}

uint64_t HardwareNode::NextDutyUs(uint64_t now_us) const {
  const Impl& s = *impl_;
  // Tick completes an echoed probe with its own clock reading, taken before
  // it receives anything; the next one is the first known to follow receipt.
  if (s.pending_probe_send_us_ != 0) return now_us;
  uint64_t next_us = std::numeric_limits<uint64_t>::max();
  const auto due = [&next_us, now_us](uint64_t at_us) {
    next_us = std::min(next_us, at_us > now_us
                                    ? at_us
                                    : SaturatingAdd(now_us, Impl::kRetryUs));
  };
  // Clock probe: every kProbePeriodUs, replaced once more than ProbeRetryUs
  // goes unanswered. A closed socket's reopen stands in for it, and for the
  // command below: neither can go out before it.
  const bool socket_closed = s.socket_retry_.in_outage() && !s.peer_.IsOpen();
  if (socket_closed) {
    due(s.socket_retry_.NextAttemptUs(now_us));
  } else if (!s.probe_waiting_) {
    due(s.last_probe_send_us_ == 0
            ? now_us
            : SaturatingAdd(s.last_probe_send_us_, Impl::kProbePeriodUs));
  } else {
    due(SaturatingAdd(s.last_probe_send_us_, s.ProbeRetryUs(now_us) + 1));
  }
  if (s.status_pub_) {
    due(s.statuses_published_ == 0
            ? now_us
            : SaturatingAdd(s.last_status_us_, Impl::kStatusPeriodUs));
  }
  // Each merged owner's timeout. That some owner is merged is Tick's
  // any_subsystem_active, which with the boot gates every command.
  bool any_subsystem_active = false;
  for (const auto& tracker : s.subsystems_) {
    if (const auto expires_us = tracker.merge.ExpiresAtUs()) {
      due(*expires_us);
      any_subsystem_active = true;
    }
  }
  if (!socket_closed && s.last_boot_id_ != 0 &&
      (any_subsystem_active || s.last_sent_had_active_subsystem_)) {
    // Tick's own send rule: immediate, coalescing flush, or heartbeat.
    due(s.CommandDueUs(now_us));
  }
  // No config push: Tick pushes only on receiving a State, which wakes the
  // loop itself.
  return next_us;
}

HardwareNode::Wait HardwareNode::Pass(uint64_t now_us) {
  Impl& s = *impl_;
  // CPU budget: the window restarts at the first pass after it ended.
  // Evaluated before TickWithBudget() so the receive loop never exceeds the
  // window's remaining kDatagramBudget (REQ-RT-20), even across staggered
  // bursts or timed duties that wake mid-window.
  if (s.cpu_window_passes_ == 0 || now_us < s.cpu_window_start_us_ ||
      now_us - s.cpu_window_start_us_ >= kCpuWindowUs) {
    s.cpu_window_start_us_ = now_us;
    s.cpu_window_passes_ = 0;
    s.cpu_window_datagrams_ = 0;
  }
  const uint64_t remaining_datagrams =
      s.cpu_window_datagrams_ < kDatagramBudget
          ? kDatagramBudget - s.cpu_window_datagrams_
          : 0;
  const int receive_budget =
      static_cast<int>(std::min<uint64_t>(kReceiveBudget, remaining_datagrams));
  s.TickWithBudget(*this, now_us, receive_budget);
  ++s.wakeups_.passes;

  // The per-source counters four times a second, which is enough for a
  // viewer. Heartbeat and dispatch count on every pass, from this loop, as an
  // event-loop node's loop thread stores its own dispatch count at each
  // dispatch: the launcher's stall check samples it, and a sample up to
  // 250 ms old plus a short pause would read as a stall.
  if (now_us >= s.next_introspection_us_) {
    PublishIntrospection();
    s.next_introspection_us_ =
        SaturatingAdd(now_us, Impl::kIntrospectionPeriodUs);
  } else {
    s.RefreshLiveness();
  }
  s.next_liveness_us_ = SaturatingAdd(now_us, Impl::kLivenessBackstopUs);

  // Every request subscriber is armed before the loop may sleep: a request
  // published after its arm notifies wake_wait_, and one published before it
  // fails the arm (talOS/rtms README.md "Wake channel"). Each subscriber runs
  // its own StallGuard through WakeChannelWait::arm_reader so steady UDP
  // traffic or another active subsystem cannot mask a stalled request arm.
  bool retry_immediately = s.tick_receive_capped_;
  for (auto& tracker : s.subsystems_) {
    // One without a slot cannot be armed; each Tick's read retries the
    // claim, and the longest wait bounds the time to the next Tick.
    auto* subscriber = tracker.subscriber.get();
    if (!subscriber || !subscriber->registered()) continue;
    if (s.wake_wait_.arm_reader(tracker.stall_guard, [&s, subscriber] {
          return s.seams_.arm_request != nullptr
                     ? s.seams_.arm_request(*subscriber)
                     : subscriber->arm_wake();
        })) {
      retry_immediately = true;
    }
  }
  s.wakeups_.stalled_arms = s.wake_wait_.loss().stalled_arms;

  const uint64_t timed_us = std::min({NextDutyUs(now_us), s.next_liveness_us_,
                                      s.next_introspection_us_,
                                      SaturatingAdd(now_us, s.max_wait_us_)});

  ++s.cpu_window_passes_;
  s.cpu_window_datagrams_ += s.tick_datagrams_;
  if (s.cpu_window_passes_ >= kPassBudget ||
      s.cpu_window_datagrams_ >= kDatagramBudget) {
    // Spent: input waits for the window's end, a duty does not.
    ++s.wakeups_.throttled;
    return {
        std::min(SaturatingAdd(s.cpu_window_start_us_, kCpuWindowUs), timed_us),
        true};
  }

  if (retry_immediately) {
    return {now_us, false};
  }
  return {timed_us, false};
}

bool HardwareNode::OpenWaits() {
  Impl& s = *impl_;
  // The loop sleeps until there is something to do: a datagram from the
  // gateway, a request on any /hw/request topic (each subscriber's slot
  // names wake_wait_), a stop, or the next time-driven duty.
  try {
    s.poller_.emplace();
    if (s.peer_.NativeFd() >= 0) {
      s.poller_->add_fd(s.peer_.NativeFd());
    } else if (!s.socket_retry_.in_outage()) {
      throw std::runtime_error("the UDP socket has no fd");
    }
    if (!s.wake_wait_.open(*s.poller_, "hardware_node: cannot wait for input",
                           static_cast<std::int64_t>(Impl::kRetryUs),
                           s.seams_.make_wake_receiver)) {
      CloseWaits();
      s.max_wait_us_ = Impl::kRetryUs;
      s.wakeups_.wait_fallbacks = s.wake_wait_.loss().wake_fallbacks;
      return false;
    }
    // A stop (SIGINT, SIGTERM, process::RequestStop) makes the stop pipe
    // readable, which ends the wait at once. The throttle poller watches only
    // the stop pipe so CPU-budget shedding (`ignore_input`) wakes immediately
    // on shutdown or timed duties without spinning on flooded input fds
    // (REQ-RT-20).
    s.throttle_poller_.emplace();
    if (const int stop_fd = talos::process::StopFd(); stop_fd >= 0) {
      s.poller_->add_fd(stop_fd);
      s.throttle_poller_->add_fd(stop_fd);
    }
    for (auto& tracker : s.subsystems_) {
      if (tracker.subscriber) {
        tracker.subscriber->set_wake_receiver(s.wake_wait_.id());
      }
    }
    s.max_wait_us_ = Impl::kMaxWaitUs;
    return true;
  } catch (const std::exception& e) {
    s.FallBackToPolling(*this, e.what());
    return false;
  }
}

void HardwareNode::Impl::FallBackToPolling(HardwareNode& node,
                                           const char* reason) {
  // Out of descriptors, say: the bridge still runs, at the cost of a
  // pass every kRetryUs, as a node's loop falls back to polling.
  node.CloseWaits();
  max_wait_us_ = kRetryUs;
  wake_wait_.record_fallback("hardware_node: cannot wait for input", reason,
                             static_cast<std::int64_t>(kRetryUs));
  wakeups_.wait_fallbacks = wake_wait_.loss().wake_fallbacks;
}

void HardwareNode::CloseWaits() {
  Impl& s = *impl_;
  for (auto& tracker : s.subsystems_) {
    if (tracker.subscriber) tracker.subscriber->set_wake_receiver(0);
  }
  s.wake_wait_.close();
  s.throttle_poller_.reset();
  s.poller_.reset();
}

int HardwareNode::Run(int duration_s) {
  Impl& s = *impl_;
  talos::process::InstallStopHandlers();
  // The merge runs in the highest loop tier: on Linux above every node's
  // SCHED_FIFO priority, so a busy node cannot delay the command the RoboRIO
  // is waiting for; the CPU budget (kCpuWindowUs) keeps it from starving those
  // nodes in turn. macOS shares the time-constraint band with control nodes
  // using kWakeBudgetUs. Simulation stays an ordinary process unless
  // TALOS_REALTIME=1 asks otherwise.
  talos::process::RealtimeOutcome realtime{
      .tier = talos::process::LoopTier::kBridge};
  if (talos::process::RealtimeRequested(s.simulation_)) {
    realtime = talos::process::ConfigureRealtime(
        {.period = std::chrono::microseconds{Impl::kWakeBudgetUs},
         .tier = realtime.tier});
  }
  if (s.registration_) s.registration_->set_realtime(realtime);
  OpenWaits();

  // The node clock (Node::now() reads the same Poller clock), not
  // std::chrono::steady_clock: on macOS the two differ by time asleep, and
  // the clock mapping on /hw/status must land in the nodes' time.
  const auto clock_us = [] {
    return static_cast<uint64_t>(event::Poller::now().nanos() / kNsPerUs);
  };
  const uint64_t start_us = clock_us();
  const uint64_t end_us =
      duration_s > 0
          ? SaturatingAdd(start_us, static_cast<uint64_t>(duration_s) * kUsPerS)
          : std::numeric_limits<uint64_t>::max();
  bool woke_readable = false;
  // Set where the loop ends at --duration-s, so a stop that lands after
  // that break still counts as a run that reached its duration.
  bool reached_duration = false;
  while (!talos::process::stop_requested.load()) {
    s.wake_wait_.drain();
    const uint64_t now_us = clock_us();
    if (now_us >= end_us) {
      reached_duration = true;
      break;
    }
    const Wait wait = Pass(now_us);
    if (woke_readable) {
      if (s.tick_datagrams_ > 0) ++s.wakeups_.udp;
      if (s.tick_requests_ > 0) ++s.wakeups_.request;
      woke_readable = false;
    }
    const uint64_t until_us = std::min(wait.until_us, end_us);
    if (until_us <= now_us) continue;
    const auto to_poller_deadline = [](uint64_t at_us) {
      constexpr uint64_t kMaxPollerUs =
          static_cast<uint64_t>(std::numeric_limits<std::int64_t>::max()) /
          kNsPerUs;
      return event::MonotonicTime::from_nanos(
          static_cast<std::int64_t>(std::min(at_us, kMaxPollerUs) * kNsPerUs));
    };
    if (wait.ignore_input || !s.poller_) {
      // CPU budget spent (`ignore_input`) or polling fallback (`!poller_`):
      // wait on the stop-only poller (or pselect on StopFd if no poller fd was
      // available) so flooded UDP/request fds cannot spin the loop while
      // shutdown and timed duties still wake cleanly without blind sleep_for
      // (REQ-RT-20).
      if (s.throttle_poller_) {
        const auto reason =
            s.throttle_poller_->wait_until(to_poller_deadline(until_us));
        if (reason == event::Poller::WakeReason::DEADLINE) {
          if (!wait.ignore_input) ++s.wakeups_.deadline;
        } else if (s.throttle_poller_->reported_readable(
                       talos::process::StopFd())) {
          static_cast<void>(talos::process::ConsumeStopWake());
        }
      } else {
        const int stop_fd = talos::process::StopFd();
        bool stop_woke = false;
        for (;;) {
          if (talos::process::stop_requested.load()) {
            stop_woke = true;
            break;
          }
          const uint64_t cur_us = clock_us();
          if (cur_us >= until_us) break;
          const uint64_t rem_us = until_us - cur_us;
#if defined(_WIN32)
          const int timeout_ms = static_cast<int>(
              std::min<uint64_t>(std::max<uint64_t>(1, (rem_us + 999) / 1000),
                                 static_cast<uint64_t>(
                                     std::numeric_limits<int>::max())));
          if (stop_fd >= 0) {
            WSAPOLLFD pfd{};
            pfd.fd = static_cast<SOCKET>(static_cast<std::uintptr_t>(stop_fd));
            pfd.events = POLLRDNORM;
            const int rc = ::WSAPoll(&pfd, 1, timeout_ms);
            if (rc > 0 &&
                (pfd.revents & (POLLRDNORM | POLLHUP | POLLERR)) != 0) {
              static_cast<void>(talos::process::ConsumeStopWake());
              stop_woke = true;
              break;
            }
            if (rc == 0 || rc < 0) break;
          } else {
            break;
          }
#else
          timespec ts{
              .tv_sec = static_cast<time_t>(rem_us / kUsPerS),
              .tv_nsec = static_cast<long>((rem_us % kUsPerS) * kNsPerUs),
          };
          fd_set read_fds;
          FD_ZERO(&read_fds);
          int nfds = 0;
          if (stop_fd >= 0 && stop_fd < FD_SETSIZE) {
            FD_SET(stop_fd, &read_fds);
            nfds = stop_fd + 1;
          }
          const int rc = ::pselect(nfds, nfds > 0 ? &read_fds : nullptr,
                                   nullptr, nullptr, &ts, nullptr);
          if (rc > 0 && stop_fd >= 0 && FD_ISSET(stop_fd, &read_fds)) {
            static_cast<void>(talos::process::ConsumeStopWake());
            stop_woke = true;
            break;
          }
          if (rc == 0 || (rc < 0 && errno != EINTR)) break;
#endif
        }
        if (!stop_woke && !wait.ignore_input) ++s.wakeups_.deadline;
      }
      continue;
    }
    if (s.seams_.before_wait != nullptr) s.seams_.before_wait();
    const auto reason = s.poller_->wait_until(to_poller_deadline(until_us));
    if (reason == event::Poller::WakeReason::DEADLINE) {
      ++s.wakeups_.deadline;
    } else {
      woke_readable = true;
      // A stop ends the loop at its check above. Bytes a cleared stop left
      // are read out, or the level-triggered wait would never block again.
      if (s.poller_->reported_readable(talos::process::StopFd())) {
        static_cast<void>(talos::process::ConsumeStopWake());
      }
    }
  }
  const uint64_t stop_us = clock_us();
  SendShutdownNeutral(stop_us);
  const uint64_t ran_us = ElapsedUs(stop_us, start_us);
  CloseWaits();
  s.peer_.Close();

  PublishIntrospection();
  if (s.registration_) s.registration_->mark_quiesced();

  std::printf("hardware_node: states=%llu commands=%llu\n",
              static_cast<unsigned long long>(s.states_received_),
              static_cast<unsigned long long>(s.commands_sent_));
  std::printf("hardware_node: identity_rejected=%llu ownership_rejected=%llu\n",
              static_cast<unsigned long long>(s.identity_rejected_),
              static_cast<unsigned long long>(s.ownership_rejected_));
  // timed_out= is OwnerSilent at the last Tick, as /hw/status reported it,
  // not the merge's timed_out, which every controller transition and an
  // owner never heard hold true.
  for (const auto& tracker : s.subsystems_) {
    std::printf(
        "hardware_node: sub=%s requests=%llu timeouts=%llu timed_out=%d\n",
        tracker.name.c_str(), static_cast<unsigned long long>(tracker.requests),
        static_cast<unsigned long long>(tracker.timeouts),
        tracker.silent ? 1 : 0);
  }
  std::printf(
      "hardware_node: passes=%llu wakeups udp=%llu request=%llu "
      "deadline=%llu throttled=%llu wait_fallbacks=%llu\n",
      static_cast<unsigned long long>(s.wakeups_.passes),
      static_cast<unsigned long long>(s.wakeups_.udp),
      static_cast<unsigned long long>(s.wakeups_.request),
      static_cast<unsigned long long>(s.wakeups_.deadline),
      static_cast<unsigned long long>(s.wakeups_.throttled),
      static_cast<unsigned long long>(s.wakeups_.wait_fallbacks));
  const protocol::UdpStats& udp = s.peer_.stats();
  std::printf(
      "hardware_node: send_failures=%llu socket_reopens=%llu "
      "sequence_gaps=%llu decode_failures=%llu send_would_block=%llu\n",
      static_cast<unsigned long long>(s.socket_counters_.send_failures),
      static_cast<unsigned long long>(s.socket_counters_.reopens),
      static_cast<unsigned long long>(udp.sequence_gaps),
      static_cast<unsigned long long>(udp.decode_failures),
      static_cast<unsigned long long>(udp.send_would_block));
  // A log that failed or has a gap exits 1, as RunMain does for event-loop
  // nodes.
  bool log_incomplete = false;
  if (s.log_) {
    // The run's EXIT, as an event loop's end_run writes: a log with it holds
    // a GAP record for every gap (the flush closes one still open), so input
    // replay judges it by them rather than refusing it as cut short.
    const event::MonotonicTime now = event::Poller::now();
    s.log_->finish(event::Context{
        .kind = event::EventKind::EXIT, .event_time = now, .now = now});
    s.log_->flush();
    s.ReportLogFailure();
    PublishIntrospection();
    std::printf(
        "hardware_node: recording_failed=%d recording_capped=%d "
        "recording_gaps=%llu records_lost=%llu\n",
        s.log_->failed(), s.log_->capped(),
        static_cast<unsigned long long>(s.log_->gaps()),
        static_cast<unsigned long long>(s.log_->lost_records()));
    log_incomplete = s.log_->incomplete();
  }
  std::fflush(stdout);
  // A run without one State never heard the controller. Only a run that
  // reached its own --duration-s (a bridge run directly) exits 1 for it; under
  // the launcher, a stop exits 0 and the stderr warning + session_report are
  // the evidence.
  if (s.states_received_ == 0) {
    std::fprintf(stderr,
                 "hardware_node warning: ended without receiving a State "
                 "from the controller at %s:%u (ran %.1f s)\n",
                 s.remote_ip_.c_str(), static_cast<unsigned>(s.remote_port_),
                 static_cast<double>(ran_us) / static_cast<double>(kUsPerS));
  }
  const bool unheard = s.states_received_ == 0 && reached_duration;
  return log_incomplete || unheard ? 1 : 0;
}

}  // namespace talos::hardware
