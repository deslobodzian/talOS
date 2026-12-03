#pragma once

#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/event_loop_base.h"
#include "talOS/events/handles.h"
#include "talOS/events/recorder.h"
#include "talOS/events/scheduler.h"
#include "talOS/events/time.h"
#include "talOS/rtms/rtms.h"

namespace talos::event {

namespace detail {
struct InputReplayAccess;  // input_replay.h
}  // namespace detail

// A bounded overwriting topic, with the same retained window as RTMS.
class SimulatedChannel {
 public:
  explicit SimulatedChannel(std::uint32_t message_bytes)
      : message_bytes_{message_bytes}, data_(MAX_SLOTS * message_bytes) {}

  std::uint32_t message_bytes() const { return message_bytes_; }
  std::uint64_t next_sequence() const { return count_; }
  std::uint64_t oldest_sequence() const {
    // RTMS reserves the potentially in-progress writer slot even when idle.
    return std::max(floor_, count_ >= MAX_SLOTS ? count_ - MAX_SLOTS + 1 : 0);
  }

 private:
  // Input replay's hook (input_replay.h, detail::InputReplayAccess, the
  // only caller): numbers the next publication `sequence`, as a writer
  // whose messages before it no reader can read any longer, as if lapped:
  // a watcher behind them takes `sequence` next and counts them in its
  // Context::dropped, as RTMS counts lapped messages. Misused, a topic's
  // sequences jump and messages published before are lost to every reader
  // that had not taken them. A sequence below next_sequence() throws
  // std::invalid_argument; next_sequence() itself changes nothing.
  friend struct detail::InputReplayAccess;
  void skip_to(std::uint64_t sequence) {
    if (sequence < count_) {
      throw std::invalid_argument(
          "a simulated topic's sequence cannot go back");
    }
    if (sequence == count_) return;
    floor_ = sequence;
    count_ = sequence;
  }
  std::uint64_t floor_{0};  // the oldest sequence skip_to left readable

 public:
  std::uint64_t publish(std::span<const std::byte> bytes,
                        MonotonicTime publish_time) {
    const std::size_t slot = count_ % MAX_SLOTS;
    const std::size_t offset = slot * message_bytes_;
    std::memset(data_.data() + offset, 0, message_bytes_);
    std::memcpy(data_.data() + offset, bytes.data(),
                std::min<std::size_t>(bytes.size(), message_bytes_));
    publish_times_[slot] = publish_time;
    return count_++;
  }

  void copy_to(std::uint64_t sequence, std::span<std::byte> destination) const {
    check_sequence(sequence);
    std::memcpy(destination.data(),
                data_.data() + (sequence % MAX_SLOTS) * message_bytes_,
                message_bytes_);
  }

  MonotonicTime publish_time(std::uint64_t sequence) const {
    check_sequence(sequence);
    return publish_times_[sequence % MAX_SLOTS];
  }

  // The schema of the first endpoint registered on this topic, which every
  // later one must match, as an RTMS segment's header enforces.
  const schema::Identity& schema() const { return schema_; }
  void set_schema(const schema::Identity& schema) {
    schema_ = schema::Identity{schema.name, schema.hash, {}};
  }

 private:
  void check_sequence(std::uint64_t sequence) const {
    if (sequence < oldest_sequence() || sequence >= count_) {
      throw std::out_of_range("simulated topic sequence is not retained");
    }
  }
  std::uint32_t message_bytes_;
  std::uint64_t count_{0};
  std::vector<std::byte> data_;
  std::array<MonotonicTime, MAX_SLOTS> publish_times_{};
  schema::Identity schema_;
};

// Topics shared between simulated loops in one test.
class SimulationEnvironment {
 public:
  // Looks the topic up without building a key string, so a harness that reads
  // and writes topics every tick (SimHardware) does not allocate in a test's
  // AllocationProbe window.
  SimulatedChannel& channel(std::string_view name,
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

  // The channel for an endpoint of `schema`: an endpoint of another schema
  // is refused, naming both, like an RTMS attach.
  SimulatedChannel& channel(std::string_view name, std::uint32_t message_bytes,
                            const schema::Identity& schema) {
    SimulatedChannel& found = channel(name, message_bytes);
    if (found.schema().name.empty()) {
      found.set_schema(schema);
    } else if (!(found.schema() == schema)) {
      throw RegistrationError("topic '" + std::string{name} + "' carries " +
                              schema::Describe(found.schema()) +
                              "; this endpoint uses " +
                              schema::Describe(schema));
    }
    return found;
  }

 private:
  std::map<std::string, SimulatedChannel, std::less<>> channels_;
};

// A loop on a virtual clock.
//
// Without an injected pause, time jumps straight to the next event: a timer's
// deadline or, under Delivery::ON_PUBLISH, an unread publication on a prompt
// watcher, which the realtime loop would be woken for, or, at once, the
// backlog a capped drain left (drain_messages). No jitter, scheduling
// latency or wall-clock dependence. Pauses advance the clock without
// dispatch, reproducing overdue timers and transport overflow. Identical
// inputs and pauses produce identical logs; the realtime loop then proves the
// same dispatch contract holds when timing is messy.
template <RecorderPolicy Recorder = NullRecorder>
class SimulatedEventLoop
    : public EventLoopBase<SimulatedEventLoop<Recorder>, Recorder> {
  using Base = EventLoopBase<SimulatedEventLoop<Recorder>, Recorder>;
  friend Base;

 public:
  struct Options {
    Duration tick_period{std::chrono::milliseconds{1}};
    std::size_t max_messages_per_tick{64};
    // As on the realtime loop, so a simulation delivers when the robot would.
    // Under Delivery::ON_PUBLISH a prompt watcher's publication is an event
    // at its publication time that drains the loop, as the realtime loop's
    // wake does; no notification can be lost, so there is no backstop.
    // tick_period matters only under Delivery::POLL.
    Delivery delivery{Delivery::POLL};
    // The clock's origin: where it starts and what the manifest's timer
    // offsets count from. Input replay (input_replay.h) starts at the
    // recorded node's, so recorded times mean what they meant live.
    MonotonicTime start{};
    // When the run begins, if after `start`: the schedule set up before the
    // run counts from here, and the clock jumps here at the first run, as
    // the realtime loop's schedule counts from its run() rather than its
    // origin (construction runs between the two). Input replay sets it to
    // the recorded node's run start (RecordedSession::run_start), so its
    // timers fire at the recorded deadlines.
    std::optional<MonotonicTime> run_start;
  };

  // How often the loop has drained its watched topics, as on the realtime
  // loop.
  std::uint64_t drains() const { return drains_; }

  explicit SimulatedEventLoop(SimulationEnvironment& environment,
                              Options options = Options{})
      : environment_{&environment},
        options_{Checked(options)},
        now_{options.start} {
    this->set_start_time(options.start);
  }

  SimulatedEventLoop(SimulationEnvironment& environment, Recorder recorder,
                     Options options = Options{})
      : Base{std::move(recorder)},
        environment_{&environment},
        options_{Checked(options)},
        now_{options.start} {
    this->set_start_time(options.start);
  }

  // Fixed before the first run, like the realtime loop's.
  void set_delivery(Delivery delivery) {
    if (this->registration_closed()) {
      throw std::logic_error("delivery is fixed once the run starts");
    }
    options_.delivery = delivery;
  }
  Delivery delivery() const { return options_.delivery; }
  std::size_t max_messages_per_tick() const {
    return options_.max_messages_per_tick;
  }

  using SendOutcome = typename Base::SendOutcome;

  MonotonicTime now_impl() const { return now_; }

  void arm_timer(std::uint16_t id, MonotonicTime deadline, Duration period) {
    this->arm_scheduled_timer(scheduler_, id, deadline, period);
  }

  void disarm_timer(std::uint16_t id) {
    this->disarm_scheduled_timer(scheduler_, id);
  }

  // Publishes onto a topic from outside any loop, as a sensor or another
  // process would.
  // Harness input, like a byte topic's write: it carries no schema, so any
  // trivially copyable message of the topic's size goes.
  template <typename Message>
    requires std::is_trivially_copyable_v<Message>
  std::uint64_t inject(std::string_view topic, const Message& message) {
    return environment_
        ->channel(topic, static_cast<std::uint32_t>(sizeof(Message)))
        .publish(
            std::span<const std::byte>{
                reinterpret_cast<const std::byte*>(&message), sizeof(Message)},
            now_);
  }

  void run_for(Duration duration) { run_until(now_ + duration); }

  // Whether the first run has begun, arming the manifest's timers (and the
  // poll tick); before it next_deadline() is not yet meaningful.
  bool started() const { return started_; }

  // When the next run would first dispatch: the earliest armed deadline or,
  // under Delivery::ON_PUBLISH, the earliest publication time of a prompt
  // watcher's next unread message (at or before now when one is already
  // waiting, such as one another loop published at this instant after this
  // loop ran); MonotonicTime::max() with nothing pending, or once the loop
  // has exited. A harness stepping several loops advances them all to the
  // earliest of theirs, so none runs past a time another has not reached,
  // and runs a loop again at one instant while it is due there
  // (talos::testing::Sim).
  // A drain that left a backlog (see drain_messages) makes the loop due at
  // now.
  MonotonicTime next_deadline() const {
    if (started_ && !this->running()) return MonotonicTime::max();
    return std::min({scheduler_.next_deadline(),
                     next_publication().value_or(MonotonicTime::max()),
                     backlog_ ? now_ : MonotonicTime::max()});
  }

  // The topics of the prompt watchers with an unread message published by
  // `at`, then, after a drain that left a backlog, those of the other
  // sequence watchers with one, in registration order: what keeps the loop
  // due at `at`. For an error that names them; it allocates.
  std::vector<std::string> due_prompt_topics(MonotonicTime at) const {
    std::vector<std::string> topics;
    for (const std::uint16_t id : prompt_watchers_) {
      const std::optional<MonotonicTime> published = next_publication(id);
      if (published && *published <= at) {
        topics.push_back(this->manifest()[id].name);
      }
    }
    if (!backlog_) return topics;
    for (std::size_t id = 0; id < this->sources().size(); ++id) {
      const auto watcher = static_cast<std::uint16_t>(id);
      if (redrains(watcher)) {
        const std::optional<MonotonicTime> published =
            next_publication(watcher);
        if (published && *published <= at) {
          topics.push_back(this->manifest()[id].name);
        }
      }
    }
    return topics;
  }

  // Drains between timers (woken, or for a backlog) one run_until() makes at
  // one instant before it throws std::runtime_error: a handler that
  // publishes on a prompt watcher of its own loop, or on a backlogged one,
  // directly or through another of its handlers, at every delivery would
  // otherwise never let simulated time advance. A legitimate backlog needs at
  // most one full ring plus a confirming pass — `(MAX_SLOTS - 1) / 64 + 2`
  // (17) drains at the default cap of 64; before a timer, run_until() also
  // caps its pre-timer catch-up drain at that same pass bound.
  static constexpr std::size_t kMaxWokenDrainsPerInstant = 1000;

  // A stopped process's clock advances without draining or firing timers.
  void advance_until(MonotonicTime end) {
    if (end < now_)
      throw std::invalid_argument("simulation clock went backward");
    now_ = end;
  }

  // Runs to `end` and returns. The loop is quiescent between calls, which is
  // what makes stepping useful: the test can inject messages and re-arm timers
  // in between, exactly as the outside world would.
  //
  // Events run in time order, and at one instant as the realtime loop runs
  // them: every timer due by now first, each after its drain (which
  // delivers any prompt publication made by then, stamped with the timer's
  // deadline), then, under Delivery::ON_PUBLISH, a woken drain for a prompt
  // publication still unread, as the realtime loop's wake after its timer
  // pass. So a publication at a timer's deadline costs one drain, not two,
  // and one a handler makes on a prompt watcher of this loop is delivered at
  // that same instant. Throws std::logic_error if called re-entrantly while
  // already running, and std::runtime_error naming the prompt topics still due
  // after kMaxWokenDrainsPerInstant woken drains at one instant.
  void run_until(MonotonicTime end) {
    typename Base::RunScope in_run{*this};

    if (!started_) {
      scheduler_.reserve(this->manifest().size() + 1);
      this->begin_run();
      const MonotonicTime run_start =
          options_.run_start.value_or(options_.start);
      scheduler_.shift(run_start - options_.start);
      now_ = std::max(now_, run_start);
      if (options_.delivery == Delivery::POLL) {
        scheduler_.schedule(INTERNAL_POLL_TIMER_ID,
                            run_start + options_.tick_period,
                            options_.tick_period);
      } else if (options_.delivery == Delivery::ON_PUBLISH) {
        // With no prompt watcher only timers are events: the loop runs as
        // BEFORE_TIMERS, as the realtime loop does.
        for (const auto& source : this->sources()) {
          if (source.prompt) {
            prompt_watchers_.push_back(source.registration.id);
          }
        }
      }
      started_ = true;
    }

    std::optional<MonotonicTime> woken_at;
    std::size_t woken_drains = 0;
    while (this->running_state()) {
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

      // Nothing but a prompt publication or a backlog is due: the realtime
      // loop's backlog drain or wake. Preserve woken=true when a woken drain
      // left the backlog or a prompt watcher is also due, so concurrent prompt
      // watchers keep publish-time event_time while quiet watchers keep drain
      // time.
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
      while (this->running_state() &&
             scheduler_.pop_expired(now_, expiration)) {
        fire(expiration);
      }
    }

    if (now_ < end) {
      now_ = end;
    }
  }

  // Input replay's steps (input_replay.h), between run_until() calls, to
  // repeat a recorded run's drains and firings in its recorded order.
  //
  // Runs the timers due by now, in (deadline, id) order, each after its
  // drains, as run_until() runs them, through the first firing of timer
  // `id`, and returns whether it fired; false when none of them was `id`.
  // Nothing else due now runs. Throws std::logic_error before the first
  // run_until().
  bool run_timers_through(std::uint16_t id) {
    return run_timers_found_at(id, now_);
  }

  // One drain now, as the realtime loop's woken drain (a wake, a failed arm
  // or its backstop): every watcher in registration order, a prompt
  // watcher's message (Delivery::ON_PUBLISH) stamped with its publication
  // time, any other with now. With `woken` false, every message is stamped
  // with now, as a timer pass's drain at its deadline stamps it. Nothing
  // else runs. Throws std::logic_error before the first run_until().
  void drain_now(bool woken = true) {
    typename Base::RunScope in_run{*this};
    require_started();
    if (this->running_state()) drain_messages(now_, woken);
  }

  // Ends the run and closes the log. Call once, after the last run_until.
  void finish() {
    if (started_ && !finished_) {
      this->end_run(now_);
      finished_ = true;
    }
  }

  ~SimulatedEventLoop() { finish(); }

 private:
  // Input replay's hooks (input_replay.h, detail::InputReplayAccess, the
  // only caller): watcher `id`'s next unread sequence, and moving it on, as
  // a reader that attached there (or last took the message before it): the
  // next message it takes counts those between in its Context::dropped
  // (sequence less the cursor). Misused, a watcher skips messages it should
  // have received and reports them dropped. Moving it back, or naming a
  // source that is not a watcher, throws std::invalid_argument; a sequence
  // past the topic's next publication leaves it reading from there.
  friend struct detail::InputReplayAccess;
  std::uint64_t next_sequence(std::uint16_t id) const {
    require_watcher(id);
    return cursors_[id].sequence;
  }
  void set_next_sequence(std::uint16_t id, std::uint64_t sequence) {
    require_watcher(id);
    if (sequence < cursors_[id].sequence) {
      throw std::invalid_argument(
          "a simulated watcher's next sequence cannot go back");
    }
    cursors_[id].sequence = sequence;
  }
  // Input replay's hook (input_replay.h, detail::InputReplayAccess, the
  // only caller): run_timers_through(id), but as a loop that overran and
  // found those timers due only at `found`: each counts the periods it
  // missed by then (Context::sequence, its source's dropped counter) and
  // its next deadline that many periods on, on its phase, so the deadlines
  // between never fire. The clock stays at now: each fires at now, stamped
  // with its deadline, after its drains, and a timer due after now does not
  // run. Misused, a timer skips deadlines it should have fired at and
  // reports them missed. A `found` before now throws std::invalid_argument,
  // since missed periods cannot be taken back; now itself is
  // run_timers_through(id).
  bool run_timers_found_at(std::uint16_t id, MonotonicTime found) {
    typename Base::RunScope in_run{*this};
    require_started();
    if (found < now_) {
      throw std::invalid_argument(
          "a simulated loop cannot find its timers due before now");
    }
    Expiration expiration{};
    while (this->running_state() && scheduler_.next_deadline() <= now_ &&
           scheduler_.pop_expired(found, expiration)) {
      fire(expiration);
      if (expiration.id == id) return true;
    }
    return false;
  }
  void require_watcher(std::uint16_t id) const {
    if (id >= this->sources().size() ||
        this->sources()[id].registration.kind != SourceKind::WATCHER) {
      throw std::invalid_argument("source " + std::to_string(id) +
                                  " is not a watcher of this loop");
    }
  }

  struct Cursor {
    SimulatedChannel* channel{nullptr};
    std::uint64_t sequence{0};
  };

  static Options Checked(Options options) {
    if (options.run_start && *options.run_start < options.start) {
      throw std::invalid_argument(
          "a simulated loop's run cannot start before its origin");
    }
    return options;
  }

  bool running_state() const { return this->running(); }

  void require_started() const {
    if (!started_) {
      throw std::logic_error("a simulated loop steps only once it has run");
    }
  }

  // A popped expiration: a poll tick's drain, or a timer after its drains.
  void fire(const Expiration& expiration) {
    if (expiration.id == INTERNAL_POLL_TIMER_ID) {
      drain_messages(expiration.deadline);
      return;
    }
    // Under every delivery, as on the realtime loop: repeat bounded
    // sequence drains (up to one full ring plus one confirming pass)
    // before dispatch_timer so update() + Flush() never actuate on stale
    // state while a flooded topic still cannot starve timers.
    const std::size_t max_passes =
        options_.max_messages_per_tick == 0
            ? 1
            : (MAX_SLOTS - 1) / options_.max_messages_per_tick + 2;
    for (std::size_t pass = 0; pass < max_passes; ++pass) {
      if (!drain_messages(expiration.deadline) || !this->running_state()) {
        break;
      }
    }
    if (!this->running_state()) return;
    this->dispatch_timer(expiration.id, expiration.deadline, now_,
                         expiration.cycles);
  }

  void on_register(const Registration& registration) {
    cursors_.resize(registration.id + 1);

    if (registration.kind == SourceKind::TIMER) {
      return;
    }

    SimulatedChannel& channel = environment_->channel(
        registration.name, registration.message_bytes, registration.schema);

    // A reader starts at the newest message: it is not entitled to history
    // published before it existed.
    cursors_[registration.id] = Cursor{&channel, channel.next_sequence()};
  }

  void on_exit_requested() {}
  void on_handler_exit() {}

  SendOutcome send_impl(std::uint16_t id, std::span<const std::byte> bytes) {
    Cursor& cursor = cursors_[id];
    return SendOutcome{SendStatus::OK,
                       cursor.channel->publish(bytes, this->monotonic_now())};
  }

  // Under Delivery::ON_PUBLISH, the publication time of prompt watcher
  // `id`'s next unread message, or std::nullopt when it has none.
  std::optional<MonotonicTime> next_publication(std::uint16_t id) const {
    const Cursor& cursor = cursors_[id];
    const SimulatedChannel& channel = *cursor.channel;
    if (cursor.sequence >= channel.next_sequence()) {
      return std::nullopt;
    }
    return channel.publish_time(
        std::max(cursor.sequence, channel.oldest_sequence()));
  }

  // The earliest of those over every prompt watcher: when the realtime loop
  // would next be woken, or std::nullopt when none has an unread message.
  std::optional<MonotonicTime> next_publication() const {
    std::optional<MonotonicTime> earliest;
    for (const std::uint16_t id : prompt_watchers_) {
      const std::optional<MonotonicTime> published = next_publication(id);
      if (published && (!earliest || *published < *earliest)) {
        earliest = *published;
      }
    }
    return earliest;
  }

  std::string not_settling(MonotonicTime at) const {
    std::string message =
        "simulated loop drained " + std::to_string(kMaxWokenDrainsPerInstant) +
        " times at " + std::to_string(at.nanos()) +
        " ns and these topics are still due (a zero-time publish cycle?):";
    for (const std::string& topic : due_prompt_topics(at)) {
      message += " " + topic;
    }
    return message;
  }

  // Normally deadlines and observation times coincide; a paused process
  // instead observes overdue dispatches with its advanced clock. Only
  // publications made by now_ are visible: loops sharing an environment may
  // stand at different times, and a reader never sees its future. A
  // latest-only watcher takes the newest visible message; an ordered one
  // stops at the first invisible one.
  //
  // Every watcher is drained, in registration order. A message's event time
  // is `tick_deadline`, except in a `woken` drain (one a prompt publication
  // caused) for a prompt watcher: as on the realtime loop, the loop owed it
  // a dispatch from its publication, so its event time is its publication
  // time. A watcher that is not prompt keeps the drain's time.
  //
  // Returns true when any sequence watcher stopped at max_messages_per_tick.
  // Before a timer dispatch, run_until() repeats the drain up to one full ring
  // plus one confirming pass so a burst past the per-drain cap is drained
  // before the timer runs while a flooded topic still cannot starve timers. As
  // on the realtime loop, a drain that stops at max_messages_per_tick on a
  // watcher that redrains() also sets backlog_, which makes the loop due again
  // at now (next_deadline, run_until).
  bool drain_messages(MonotonicTime tick_deadline, bool woken = false) {
    ++drains_;
    backlog_ = false;
    backlog_woken_ = false;
    bool capped = false;
    bool prompt_capped = false;
    auto& sources = this->sources();

    for (std::size_t id = 0; id < sources.size(); ++id) {
      if (sources[id].registration.kind != SourceKind::WATCHER) {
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
        if (sources[id].latest_only) {
          sequence = cursor.channel->next_sequence() - 1;
          while (sequence > first &&
                 cursor.channel->publish_time(sequence) > now_) {
            --sequence;
          }
        }
        if (cursor.channel->publish_time(sequence) > now_) break;
        const std::uint64_t dropped = sequence - cursor.sequence;
        cursor.channel->copy_to(sequence, sources[id].buffer);
        cursor.sequence = sequence + 1;

        const MonotonicTime published = cursor.channel->publish_time(sequence);
        const bool prompt =
            options_.delivery == Delivery::ON_PUBLISH && sources[id].prompt;
        this->dispatch_message(static_cast<std::uint16_t>(id),
                               woken && prompt ? published : tick_deadline,
                               now_, sequence, dropped, sources[id].buffer,
                               published);

        if (!this->running()) {
          return false;
        }
        if (sources[id].latest_only) break;
      }
      if (!sources[id].latest_only && options_.max_messages_per_tick > 0 &&
          drained == options_.max_messages_per_tick) {
        capped = true;
        if (redrains(static_cast<std::uint16_t>(id))) {
          backlog_ = true;
        } else if (options_.delivery == Delivery::ON_PUBLISH &&
                   sources[id].prompt) {
          prompt_capped = true;
        }
      }
    }
    if (backlog_) {
      backlog_woken_ = woken || prompt_capped;
    }
    return capped;
  }

  // Whether a drain that stops at the cap on watcher `id` is followed at
  // once by another: a sequence watcher no publication drains the loop for,
  // under Delivery::BEFORE_TIMERS or ON_PUBLISH (POLL's next tick drains it
  // anyway), as on the realtime loop.
  bool redrains(std::uint16_t id) const {
    const auto& source = this->sources()[id];
    return source.registration.kind == SourceKind::WATCHER &&
           !source.latest_only && options_.delivery != Delivery::POLL &&
           std::find(prompt_watchers_.begin(), prompt_watchers_.end(), id) ==
               prompt_watchers_.end();
  }

  SimulationEnvironment* environment_;
  Options options_;
  Scheduler scheduler_;
  std::vector<Cursor> cursors_;
  // The prompt watchers, in registration order (Delivery::ON_PUBLISH only).
  std::vector<std::uint16_t> prompt_watchers_;
  MonotonicTime now_{};
  bool started_{false};
  bool finished_{false};
  std::uint64_t drains_{0};
  // The last drain left a backlog (see drain_messages), and whether that
  // backlog drain keeps woken=true for any concurrent prompt watcher.
  bool backlog_{false};
  bool backlog_woken_{false};
};

}  // namespace talos::event
