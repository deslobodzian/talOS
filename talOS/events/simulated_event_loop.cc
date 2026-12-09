#include "talOS/events/simulated_event_loop.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace talos::event {

SimulatedChannel::SimulatedChannel(std::uint32_t message_bytes)
    : message_bytes_{message_bytes}, data_(MAX_SLOTS * message_bytes) {}

std::uint64_t SimulatedChannel::oldest_sequence() const {
  // RTMS reserves the potentially in-progress writer slot even when idle.
  return std::max(floor_, count_ >= MAX_SLOTS ? count_ - MAX_SLOTS + 1 : 0);
}

void SimulatedChannel::skip_to(std::uint64_t sequence) {
  if (sequence < count_) {
    throw std::invalid_argument("a simulated topic's sequence cannot go back");
  }
  if (sequence == count_) {
    return;
  }
  floor_ = sequence;
  count_ = sequence;
}

std::uint64_t SimulatedChannel::publish(std::span<const std::byte> bytes,
                                        MonotonicTime publish_time) {
  const std::size_t slot = count_ % MAX_SLOTS;
  const std::size_t offset = slot * message_bytes_;
  std::memset(data_.data() + offset, 0, message_bytes_);
  std::memcpy(data_.data() + offset, bytes.data(),
              std::min<std::size_t>(bytes.size(), message_bytes_));
  publish_times_[slot] = publish_time;
  return count_++;
}

void SimulatedChannel::copy_to(std::uint64_t sequence,
                               std::span<std::byte> destination) const {
  check_sequence(sequence);
  std::memcpy(destination.data(),
              data_.data() + (sequence % MAX_SLOTS) * message_bytes_,
              message_bytes_);
}

MonotonicTime SimulatedChannel::publish_time(std::uint64_t sequence) const {
  check_sequence(sequence);
  return publish_times_[sequence % MAX_SLOTS];
}

void SimulatedChannel::set_schema(const schema::Identity& schema) {
  schema_ = schema::Identity{schema.name, schema.hash, {}};
}

void SimulatedChannel::check_sequence(std::uint64_t sequence) const {
  if (sequence < oldest_sequence() || sequence >= count_) {
    throw std::out_of_range("simulated topic sequence is not retained");
  }
}

SimulatedChannel& SimulationEnvironment::channel(std::string_view name,
                                                 std::uint32_t message_bytes) {
  auto it = channels_.find(name);
  if (it == channels_.end()) {
    it = channels_.try_emplace(std::string{name}, message_bytes).first;
  } else if (it->second.message_bytes() != message_bytes) {
    throw std::runtime_error("topic '" + std::string{name} +
                             "' used with two different message sizes");
  }
  return it->second;
}

SimulatedChannel& SimulationEnvironment::channel(
    std::string_view name, std::uint32_t message_bytes,
    const schema::Identity& schema) {
  SimulatedChannel& found = channel(name, message_bytes);
  if (found.schema().name.empty()) {
    found.set_schema(schema);
  } else if (!(found.schema() == schema)) {
    throw RegistrationError("topic '" + std::string{name} + "' carries " +
                            schema::Describe(found.schema()) +
                            "; this endpoint uses " + schema::Describe(schema));
  }
  return found;
}

namespace detail {

SimulatedEventLoopCore::SimulatedEventLoopCore(
    SimulationEnvironment& environment, Options options)
    : environment_{&environment},
      options_{Checked(options)},
      now_{options.start} {
  set_start_time(options.start);
}

void SimulatedEventLoopCore::set_delivery(Delivery delivery) {
  if (registration_closed()) {
    throw std::logic_error("delivery is fixed once the run starts");
  }
  options_.delivery = delivery;
}

void SimulatedEventLoopCore::arm_timer(std::uint16_t id, MonotonicTime deadline,
                                       Duration period) {
  arm_scheduled_timer(scheduler_, id, deadline, period);
}

void SimulatedEventLoopCore::disarm_timer(std::uint16_t id) {
  disarm_scheduled_timer(scheduler_, id);
}

void SimulatedEventLoopCore::run_for(Duration duration) {
  run_until(now_ + duration);
}

MonotonicTime SimulatedEventLoopCore::next_deadline() const {
  if (started_ && !running()) {
    return MonotonicTime::max();
  }
  return std::min({scheduler_.next_deadline(),
                   next_publication().value_or(MonotonicTime::max()),
                   backlog_ ? now_ : MonotonicTime::max()});
}

std::vector<std::string> SimulatedEventLoopCore::due_prompt_topics(
    MonotonicTime at) const {
  std::vector<std::string> topics;
  for (const std::uint16_t id : prompt_watchers_) {
    const std::optional<MonotonicTime> published = next_publication(id);
    if (published && *published <= at) {
      topics.push_back(manifest()[id].name);
    }
  }
  if (!backlog_) {
    return topics;
  }
  for (std::size_t id = 0; id < sources().size(); ++id) {
    const auto watcher = static_cast<std::uint16_t>(id);
    if (redrains(watcher)) {
      const std::optional<MonotonicTime> published = next_publication(watcher);
      if (published && *published <= at) {
        topics.push_back(manifest()[id].name);
      }
    }
  }
  return topics;
}

void SimulatedEventLoopCore::advance_until(MonotonicTime end) {
  if (end < now_) {
    throw std::invalid_argument("simulation clock went backward");
  }
  now_ = end;
}

void SimulatedEventLoopCore::run_until(MonotonicTime end) {
  RunScope in_run{*this};

  if (!started_) {
    scheduler_.reserve(manifest().size() + 1);
    begin_run();
    const MonotonicTime run_start = options_.run_start.value_or(options_.start);
    scheduler_.shift(run_start - options_.start);
    now_ = std::max(now_, run_start);
    if (options_.delivery == Delivery::POLL) {
      scheduler_.schedule(INTERNAL_POLL_TIMER_ID,
                          run_start + options_.tick_period,
                          options_.tick_period);
    } else if (options_.delivery == Delivery::ON_PUBLISH) {
      for (const auto& src : sources()) {
        if (src.prompt) {
          prompt_watchers_.push_back(src.registration.id);
        }
      }
    }
    started_ = true;
  }

  std::optional<MonotonicTime> woken_at;
  std::size_t woken_drains = 0;
  while (running()) {
    const std::optional<MonotonicTime> timer =
        scheduler_.empty()
            ? std::nullopt
            : std::optional<MonotonicTime>{scheduler_.next_deadline()};
    const std::optional<MonotonicTime> publication = next_publication();
    const std::optional<MonotonicTime> backlog =
        backlog_ ? std::optional<MonotonicTime>{now_} : std::nullopt;
    std::optional<MonotonicTime> deadline = timer;
    if (publication && (!deadline || *publication < *deadline)) {
      deadline = *publication;
    }
    if (backlog && (!deadline || *backlog < *deadline)) {
      deadline = *backlog;
    }
    if (!deadline || *deadline > end) {
      break;
    }

    now_ = std::max(now_, *deadline);

    // Nothing but a prompt publication or a backlog is due. Preserve woken=true
    // when a woken drain left the backlog or a prompt watcher is also due.
    if (!timer || *timer > now_) {
      if (woken_at != now_) {
        woken_at = now_;
        woken_drains = 0;
      }
      if (++woken_drains > kMaxWokenDrainsPerInstant) {
        throw std::runtime_error(not_settling(now_));
      }
      const bool prompt_due = publication.has_value() && *publication <= now_;
      drain_messages(now_,
                     /*woken=*/!backlog_ || backlog_woken_ || prompt_due);
      continue;
    }

    Expiration expiration{};
    while (running() && scheduler_.pop_expired(now_, expiration)) {
      fire(expiration);
    }
  }

  if (now_ < end) {
    now_ = end;
  }
}

bool SimulatedEventLoopCore::run_timers_through(std::uint16_t id) {
  return run_timers_found_at(id, now_);
}

void SimulatedEventLoopCore::drain_now(bool woken) {
  RunScope in_run{*this};
  require_started();
  if (running()) {
    drain_messages(now_, woken);
  }
}

void SimulatedEventLoopCore::finish() {
  if (started_ && !finished_) {
    end_run(now_);
    finished_ = true;
  }
}

std::uint64_t SimulatedEventLoopCore::next_sequence(std::uint16_t id) const {
  require_watcher(id);
  return cursors_[id].sequence;
}

void SimulatedEventLoopCore::set_next_sequence(std::uint16_t id,
                                               std::uint64_t sequence) {
  require_watcher(id);
  if (sequence < cursors_[id].sequence) {
    throw std::invalid_argument(
        "a simulated watcher's next sequence cannot go back");
  }
  cursors_[id].sequence = sequence;
}

bool SimulatedEventLoopCore::run_timers_found_at(std::uint16_t id,
                                                 MonotonicTime found) {
  RunScope in_run{*this};
  require_started();
  if (found < now_) {
    throw std::invalid_argument(
        "a simulated loop cannot find its timers due before now");
  }
  Expiration expiration{};
  while (running() && scheduler_.next_deadline() <= now_ &&
         scheduler_.pop_expired(found, expiration)) {
    fire(expiration);
    if (expiration.id == id) {
      return true;
    }
  }
  return false;
}

void SimulatedEventLoopCore::require_watcher(std::uint16_t id) const {
  if (id >= sources().size() ||
      sources()[id].registration.kind != SourceKind::WATCHER) {
    throw std::invalid_argument("source " + std::to_string(id) +
                                " is not a watcher of this loop");
  }
}

SimulatedEventLoopCore::Options SimulatedEventLoopCore::Checked(
    Options options) {
  if (options.run_start && *options.run_start < options.start) {
    throw std::invalid_argument(
        "a simulated loop's run cannot start before its origin");
  }
  return options;
}

MonotonicTime SimulatedEventLoopCore::current_time() const {
  if (in_dispatch()) {
    return context().now;
  }
  return registration_closed() ? now_ : start_time();
}

void SimulatedEventLoopCore::require_started() const {
  if (!started_) {
    throw std::logic_error("a simulated loop steps only once it has run");
  }
}

void SimulatedEventLoopCore::fire(const Expiration& expiration) {
  if (expiration.id == INTERNAL_POLL_TIMER_ID) {
    drain_messages(expiration.deadline);
    return;
  }
  // Repeat bounded sequence drains (up to one full ring plus one confirming
  // pass) before dispatch_timer so timers never actuate on stale state while a
  // flooded topic still cannot starve timers.
  const std::size_t max_passes =
      options_.max_messages_per_tick == 0
          ? 1
          : (MAX_SLOTS - 1) / options_.max_messages_per_tick + 2;
  for (std::size_t pass = 0; pass < max_passes; ++pass) {
    if (!drain_messages(expiration.deadline) || !running()) {
      break;
    }
  }
  if (!running()) {
    return;
  }
  dispatch_timer(expiration.id, expiration.deadline, now_, expiration.cycles);
}

void SimulatedEventLoopCore::on_register(const Registration& registration) {
  cursors_.resize(registration.id + 1);

  if (registration.kind == SourceKind::TIMER) {
    return;
  }

  SimulatedChannel& channel = environment_->channel(
      registration.name, registration.message_bytes, registration.schema);

  // Readers start at the newest message: not entitled to prior history.
  cursors_[registration.id] = Cursor{&channel, channel.next_sequence()};
}

EventLoopCore::SendOutcome SimulatedEventLoopCore::send_impl(
    std::uint16_t id, std::span<const std::byte> bytes) {
  Cursor& cursor = cursors_[id];
  return SendOutcome{SendStatus::OK,
                     cursor.channel->publish(bytes, current_time())};
}

std::optional<MonotonicTime> SimulatedEventLoopCore::next_publication(
    std::uint16_t id) const {
  const Cursor& cursor = cursors_[id];
  const SimulatedChannel& channel = *cursor.channel;
  if (cursor.sequence >= channel.next_sequence()) {
    return std::nullopt;
  }
  return channel.publish_time(
      std::max(cursor.sequence, channel.oldest_sequence()));
}

std::optional<MonotonicTime> SimulatedEventLoopCore::next_publication() const {
  std::optional<MonotonicTime> earliest;
  for (const std::uint16_t id : prompt_watchers_) {
    const std::optional<MonotonicTime> published = next_publication(id);
    if (published && (!earliest || *published < *earliest)) {
      earliest = *published;
    }
  }
  return earliest;
}

std::string SimulatedEventLoopCore::not_settling(MonotonicTime at) const {
  std::string message =
      "simulated loop drained " + std::to_string(kMaxWokenDrainsPerInstant) +
      " times at " + std::to_string(at.nanos()) +
      " ns and these topics are still due (a zero-time publish cycle?):";
  for (const std::string& topic : due_prompt_topics(at)) {
    message += " " + topic;
  }
  return message;
}

bool SimulatedEventLoopCore::drain_messages(MonotonicTime tick_deadline,
                                            bool woken) {
  ++drains_;
  backlog_ = false;
  backlog_woken_ = false;
  bool capped = false;
  bool prompt_capped = false;
  auto& srcs = sources();

  for (std::size_t id = 0; id < srcs.size(); ++id) {
    if (srcs[id].registration.kind != SourceKind::WATCHER) {
      continue;
    }

    Cursor& cursor = cursors_[id];

    std::size_t drained = 0;
    for (; drained < options_.max_messages_per_tick &&
           cursor.sequence < cursor.channel->next_sequence();
         ++drained) {
      const std::uint64_t first =
          std::max(cursor.sequence, cursor.channel->oldest_sequence());
      std::uint64_t sequence = first;
      if (srcs[id].latest_only) {
        sequence = cursor.channel->next_sequence() - 1;
        while (sequence > first &&
               cursor.channel->publish_time(sequence) > now_) {
          --sequence;
        }
      }
      if (cursor.channel->publish_time(sequence) > now_) {
        break;
      }
      const std::uint64_t dropped = sequence - cursor.sequence;
      cursor.channel->copy_to(sequence, srcs[id].buffer);
      cursor.sequence = sequence + 1;

      const MonotonicTime published = cursor.channel->publish_time(sequence);
      const bool prompt =
          options_.delivery == Delivery::ON_PUBLISH && srcs[id].prompt;
      dispatch_message(static_cast<std::uint16_t>(id),
                       woken && prompt ? published : tick_deadline, now_,
                       sequence, dropped, srcs[id].buffer, published);

      if (!running()) {
        return false;
      }
      if (srcs[id].latest_only) {
        break;
      }
    }
    if (!srcs[id].latest_only && options_.max_messages_per_tick > 0 &&
        drained == options_.max_messages_per_tick) {
      capped = true;
      if (redrains(static_cast<std::uint16_t>(id))) {
        backlog_ = true;
      } else if (options_.delivery == Delivery::ON_PUBLISH && srcs[id].prompt) {
        prompt_capped = true;
      }
    }
  }
  if (backlog_) {
    backlog_woken_ = woken || prompt_capped;
  }
  return capped;
}

bool SimulatedEventLoopCore::redrains(std::uint16_t id) const {
  const auto& src = sources()[id];
  return src.registration.kind == SourceKind::WATCHER && !src.latest_only &&
         options_.delivery != Delivery::POLL &&
         std::find(prompt_watchers_.begin(), prompt_watchers_.end(), id) ==
             prompt_watchers_.end();
}

}  // namespace detail
}  // namespace talos::event
