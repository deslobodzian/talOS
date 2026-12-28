#include "talOS/events/realtime_event_loop.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace talos::event::detail {

namespace {

// Rate limit for stderr warnings when a watcher fails to reclaim an RTMS
// reader slot (first failure, then every 1000 attempts ~= 1 s at 1 kHz poll).
constexpr std::uint64_t kRejoinWarnInterval = 1000;

void WarnRejoinFailure(std::string_view topic, std::uint64_t failures) {
  if (failures == 1 || (failures % kRejoinWarnInterval) == 0) {
    std::fprintf(stderr,
                 "talos: event loop failed to rejoin RTMS topic %.*s "
                 "(all %zu reader slots occupied; %llu attempts failed)\n",
                 static_cast<int>(topic.size()), topic.data(), MAX_READERS,
                 static_cast<unsigned long long>(failures));
  }
}

}  // namespace

RealtimeEventLoopCore::Transport::Transport(Transport&& other) noexcept
    : queue{std::move(other.queue)},
      reader_id{std::exchange(other.reader_id, std::nullopt)},
      next_sequence{other.next_sequence},
      lost{other.lost},
      prompt{other.prompt},
      stall_guard{other.stall_guard} {}

RealtimeEventLoopCore::Transport& RealtimeEventLoopCore::Transport::operator=(
    Transport&& other) noexcept {
  if (this != &other) {
    release();
    queue = std::move(other.queue);
    reader_id = std::exchange(other.reader_id, std::nullopt);
    next_sequence = other.next_sequence;
    lost = other.lost;
    prompt = other.prompt;
    stall_guard = other.stall_guard;
  }
  return *this;
}

RealtimeEventLoopCore::Transport::~Transport() { release(); }

void RealtimeEventLoopCore::Transport::release() {
  if (reader_id && queue) {
    queue->release_reader(*reader_id);
  }
  reader_id.reset();
}

RealtimeEventLoopCore::RealtimeEventLoopCore(Options options)
    : options_{options} {
  set_start_time(clock_now());
}

void RealtimeEventLoopCore::set_delivery(Delivery delivery) {
  if (registration_closed()) {
    throw std::logic_error("delivery is fixed once the run starts");
  }
  options_.delivery = delivery;
}

RealtimeEventLoopCore::Activity RealtimeEventLoopCore::activity() const {
  Activity counts = activity_;
  const talos::event::WakeLoss channel = wake_wait_.loss();
  counts.stalled_arms = channel.stalled_arms;
  counts.wake_fallbacks = channel.wake_fallbacks;
  return counts;
}

RealtimeEventLoopCore::WakeLoss RealtimeEventLoopCore::wake_loss() const {
  const talos::event::WakeLoss channel = wake_wait_.loss();
  WakeLoss loss{.stalled_arms = channel.stalled_arms,
                .wake_fallbacks = channel.wake_fallbacks};
  for (const Transport& transport : transports_) {
    if (transport.queue) {
      loss.wake_failures += transport.queue->wake_failures();
    }
  }
  return loss;
}

void RealtimeEventLoopCore::watch_fd(int fd,
                                     std::function<void()> on_readable) {
  if (registration_closed()) {
    throw std::logic_error("fds are watched before the run starts");
  }
  if (fd < 0 || !on_readable) {
    throw std::invalid_argument("watch_fd needs an fd and a handler");
  }
  poller_.add_fd(fd);
  fd_watches_.push_back({fd, std::move(on_readable)});
}

void RealtimeEventLoopCore::replace_watch_fd(int old_fd, int new_fd) {
  for (FdWatch& watch : fd_watches_) {
    if (watch.fd == old_fd) {
      if (old_fd >= 0) {
        poller_.remove_fd(old_fd);
      }
      watch.fd = -1;
      if (new_fd >= 0) {
        poller_.add_fd(new_fd);
        watch.fd = new_fd;
      }
      return;
    }
  }
}

void RealtimeEventLoopCore::arm_timer(std::uint16_t id, MonotonicTime deadline,
                                      Duration period) {
  arm_scheduled_timer(scheduler_, id, deadline, period);
}

void RealtimeEventLoopCore::disarm_timer(std::uint16_t id) {
  disarm_scheduled_timer(scheduler_, id);
}

void RealtimeEventLoopCore::run() { run_until(MonotonicTime::max()); }

void RealtimeEventLoopCore::run_for(Duration duration) {
  run_until(clock_now() + duration);
}

void RealtimeEventLoopCore::run_until(MonotonicTime end) {
  if (options_.tick_period <= Duration::zero()) {
    throw std::invalid_argument("tick period must be positive");
  }
  if (options_.wake_backstop <= Duration::zero()) {
    throw std::invalid_argument("wake backstop must be positive");
  }
  scheduler_.reserve(manifest().size() + 1);
  RunScope in_run{*this};
  begin_run();
  if (options_.delivery == Delivery::ON_PUBLISH) {
    start_wakeups();
  }

  MonotonicTime now = clock_now();
  // Shift pre-run schedule to run() start so setup latency is not reported as
  // first-timer latency or missed periods.
  scheduler_.shift(now - start_time());
  if (options_.delivery == Delivery::POLL) {
    scheduler_.schedule(INTERNAL_POLL_TIMER_ID, now + options_.tick_period,
                        options_.tick_period);
  }

  while (keep_running()) {
    now = clock_now();

    if (now >= end) {
      break;
    }

    Expiration expiration{};
    while (keep_running()) {
      now = clock_now();
      if (!scheduler_.pop_expired(std::min(now, end), expiration)) {
        break;
      }
      if (expiration.id == INTERNAL_POLL_TIMER_ID) {
        drain_messages(expiration.deadline, now);
        continue;
      }
      // Drain any remaining sequence backlog (bounded to one ring's worth of
      // passes) before dispatch_timer so handlers never actuate on stale state
      // while a flooded topic still cannot starve timers.
      const std::size_t max_passes =
          (options_.max_messages_per_tick == 0 || options_.slots == 0)
              ? 1
              : (options_.slots - 1) / options_.max_messages_per_tick + 2;
      for (std::size_t pass = 0; pass < max_passes; ++pass) {
        if (!drain_messages(expiration.deadline, now) || !keep_running()) {
          break;
        }
        now = clock_now();
      }
      if (!keep_running()) {
        break;
      }
      now = clock_now();
      dispatch_timer(expiration.id, expiration.deadline, now,
                     expiration.cycles);
    }

    if (!keep_running()) {
      break;
    }

    // Sequence backlog left on a non-prompt watcher: drain immediately rather
    // than waiting for the next timer.
    if (backlog_) {
      const bool woken = backlog_woken_ || has_unread_prompt();
      const MonotonicTime at = clock_now();
      drain_messages(at, at, woken);
      continue;
    }

    const MonotonicTime deadline = std::min(scheduler_.next_deadline(), end);

    if (!wake_wait_.is_open()) {
      if (poller_.wait_until(deadline) == Poller::WakeReason::READABLE) {
        serve_watched_fds();
      }
      ++activity_.wakeups;
      continue;
    }

    if (const auto drain = wait_for_publication(deadline)) {
      drain_messages(*drain, clock_now(), /*woken=*/true);
    }
  }

  end_run(clock_now());
}

MonotonicTime RealtimeEventLoopCore::clock_now() const {
  return options_.now != nullptr ? options_.now() : Poller::now();
}

MonotonicTime RealtimeEventLoopCore::current_time() const {
  if (in_dispatch()) {
    return context().now;
  }
  return registration_closed() ? clock_now() : start_time();
}

void RealtimeEventLoopCore::start_wakeups() {
  for (const std::uint16_t id : watchers_) {
    transports_[id].prompt = source(id).prompt;
    if (transports_[id].prompt) {
      prompt_watchers_.push_back(id);
    }
  }
  if (prompt_watchers_.empty()) {
    return;
  }
  const auto poll_us = std::chrono::duration_cast<std::chrono::microseconds>(
                           options_.tick_period)
                           .count();
  if (!wake_wait_.open(poller_, "talos: event loop cannot be woken on publish",
                       poll_us, options_.make_wake_receiver)) {
    for (const std::uint16_t id : prompt_watchers_) {
      transports_[id].prompt = false;
    }
    prompt_watchers_.clear();
    options_.delivery = Delivery::POLL;
    return;
  }
  for (const std::uint16_t id : prompt_watchers_) {
    Transport& transport = transports_[id];
    if (transport.queue && transport.reader_id) {
      transport.queue->set_reader_wake(*transport.reader_id, wake_wait_.id());
    }
  }
}

std::optional<MonotonicTime> RealtimeEventLoopCore::wait_for_publication(
    MonotonicTime deadline) {
  for (const std::uint16_t id : prompt_watchers_) {
    Transport& transport = transports_[id];
    if (!transport.queue || !transport.reader_id) {
      continue;
    }
    if (wake_wait_.arm_reader(transport.stall_guard, [&] {
          return options_.arm_wake != nullptr
                     ? options_.arm_wake(*transport.queue, *transport.reader_id)
                     : transport.queue->arm_wake(*transport.reader_id);
        })) {
      return clock_now();
    }
  }
  const MonotonicTime now = clock_now();
  const MonotonicTime backstop =
      options_.wake_backstop < MonotonicTime::max() - now
          ? now + options_.wake_backstop
          : MonotonicTime::max();
  const auto reason = poller_.wait_until(std::min(deadline, backstop));
  ++activity_.wakeups;
  if (reason == Poller::WakeReason::READABLE) {
    serve_watched_fds();
    if (!running() || !wake_wait_.reported_readable(poller_)) {
      return std::nullopt;
    }
    wake_wait_.drain();
    return clock_now();
  }
  if (reason == Poller::WakeReason::DEADLINE && backstop < deadline) {
    return backstop;
  }
  return std::nullopt;
}

bool RealtimeEventLoopCore::keep_running() {
  if (options_.stop != nullptr && running() &&
      options_.stop->load(std::memory_order_relaxed)) {
    mark_stopped();
    poller_.wake();
  }
  return running();
}

void RealtimeEventLoopCore::serve_watched_fds() {
  for (FdWatch& watch : fd_watches_) {
    if (!running()) {
      return;
    }
    if (watch.fd >= 0 && poller_.reported_readable(watch.fd)) {
      watch.on_readable();
    }
  }
}

void RealtimeEventLoopCore::on_register(const Registration& registration) {
  transports_.resize(registration.id + 1);

  if (registration.kind == SourceKind::TIMER) {
    return;
  }

  const RTMSOptions rtms_options{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = source(registration.id).latest_only ? ReadMode::LATEST
                                                       : ReadMode::SEQUENCE,
      .publisher = registration.kind == SourceKind::SENDER,
  };

  Transport transport{};
  transport.queue.emplace(registration.name, registration.message_bytes,
                          registration.alignment, registration.schema,
                          options_.slots, rtms_options);

  if (registration.kind == SourceKind::WATCHER) {
    transport.reader_id = transport.queue->register_reader();
    if (!transport.reader_id) {
      throw RegistrationError("no reader slots available for '" +
                              registration.name + "' (RTMS reader limit " +
                              std::to_string(MAX_READERS) + ")");
    }
    transport.next_sequence =
        transport.queue->reader_sequence(*transport.reader_id);
    watchers_.push_back(registration.id);
  }

  transports_[registration.id] = std::move(transport);
}

void RealtimeEventLoopCore::on_exit_requested() { poller_.wake(); }

EventLoopCore::SendOutcome RealtimeEventLoopCore::send_impl(
    std::uint16_t id, std::span<const std::byte> bytes) {
  return send_at_impl(id, bytes, current_time().nanos());
}

EventLoopCore::SendOutcome RealtimeEventLoopCore::send_at_impl(
    std::uint16_t id, std::span<const std::byte> bytes,
    std::int64_t publish_time_ns) {
  if (id >= transports_.size()) {
    return SendOutcome{SendStatus::FAILED, 0};
  }
  std::optional<RTMSQueue>& slot = transports_[id].queue;
  if (!slot) {
    return SendOutcome{SendStatus::FAILED, 0};
  }
  RTMSQueue& queue = *slot;

  const WriteStatus status = queue.write(bytes, publish_time_ns);

  switch (status.result) {
    case WriteResult::SUCCESS:
      return SendOutcome{SendStatus::OK, status.sequence};
    case WriteResult::BUFFER_FULL:
      return SendOutcome{SendStatus::DROPPED, 0};
    default:
      return SendOutcome{SendStatus::FAILED, 0};
  }
}

bool RealtimeEventLoopCore::drain_messages(MonotonicTime tick_deadline,
                                           MonotonicTime now, bool woken) {
  ++activity_.drains;
  backlog_ = false;
  backlog_woken_ = false;
  bool capped = false;
  bool prompt_capped = false;
  auto& srcs = sources();

  // Registration order matches log recording and replay expectation.
  for (const std::uint16_t id : watchers_) {
    Transport& transport = transports_[id];
    if (!transport.queue) {
      continue;
    }
    RTMSQueue& queue = *transport.queue;
    if (!transport.reader_id) {
      rejoin(queue, transport);
      if (!transport.reader_id) {
        WarnRejoinFailure(queue.path(), count_rejoin_failure(id));
        continue;
      }
    }
    const std::size_t reader_id = *transport.reader_id;

    std::size_t drained = 0;
    for (; drained < options_.max_messages_per_tick; ++drained) {
      MessageInfo info{};

      const ReadResult result =
          queue.read_next(reader_id, srcs[id].buffer, info);

      if (result != ReadResult::OK) {
        if (result == ReadResult::TORN) {
          const std::uint64_t skipped = queue.advance_reader_to_head(reader_id);
          count_dropped(id, std::max<std::uint64_t>(skipped, 1));
          transport.next_sequence = queue.reader_sequence(reader_id);
        } else if (result == ReadResult::INACTIVE) {
          count_dropped(id, 1);
          transport.stall_guard.reset();
          transport.reader_id.reset();
          rejoin(queue, transport);
          if (!transport.reader_id) {
            WarnRejoinFailure(queue.path(), count_rejoin_failure(id));
          }
        }
        break;
      }

      transport.next_sequence = info.sequence + 1;
      transport.stall_guard.reset();
      now = clock_now();
      const MonotonicTime published =
          MonotonicTime::from_nanos(info.publish_time_ns);
      const MonotonicTime event_time =
          woken && transport.prompt ? std::min(published, now) : tick_deadline;
      dispatch_message(id, event_time, now, info.sequence,
                       info.dropped + std::exchange(transport.lost, 0),
                       srcs[id].buffer, published);

      if (!keep_running()) {
        return false;
      }
      if (srcs[id].latest_only) {
        break;
      }
    }
    if (!srcs[id].latest_only && options_.max_messages_per_tick > 0 &&
        drained == options_.max_messages_per_tick) {
      capped = true;
      if (transport.prompt) {
        prompt_capped = true;
      } else if (options_.delivery != Delivery::POLL) {
        backlog_ = true;
      }
    }
  }
  if (backlog_) {
    backlog_woken_ = woken || prompt_capped;
  }
  return capped;
}

bool RealtimeEventLoopCore::has_unread_prompt() const {
  for (const std::uint16_t id : prompt_watchers_) {
    const Transport& transport = transports_[id];
    if (transport.queue && transport.reader_id &&
        transport.queue->reader_sequence(*transport.reader_id) <
            transport.queue->writer_sequence()) {
      return true;
    }
  }
  return false;
}

void RealtimeEventLoopCore::rejoin(RTMSQueue& queue, Transport& transport) {
  transport.reader_id = queue.register_reader();
  if (!transport.reader_id) {
    return;
  }
  if (transport.prompt && wake_wait_.is_open()) {
    queue.set_reader_wake(*transport.reader_id, wake_wait_.id());
  }
  const std::uint64_t start = queue.reader_sequence(*transport.reader_id);
  if (start > transport.next_sequence) {
    transport.lost += start - transport.next_sequence;
  }
  transport.next_sequence = start;
}

}  // namespace talos::event::detail
