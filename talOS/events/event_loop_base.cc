#include "talOS/events/event_loop_base.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace talos::event {

EventLoopCore::RunScope::RunScope(EventLoopCore& loop) : loop_{loop} {
  if (loop_.in_run_.exchange(true, std::memory_order_acq_rel)) {
    throw std::logic_error("event loop is already running");
  }
}

EventLoopCore::RunScope::~RunScope() {
  loop_.in_run_.store(false, std::memory_order_release);
}

std::size_t EventLoopCore::source_counter_count() const {
  return counters_ ? manifest_.size() : 0;
}

std::uint64_t EventLoopCore::dispatch_count() const {
  return dispatch_index_.load(std::memory_order_relaxed);
}

void EventLoopCore::set_dispatch_observer(DispatchObserver* observer) {
  dispatch_observer_.store(observer, std::memory_order_release);
}

void EventLoopCore::set_prompt(std::uint16_t id) {
  if (registration_closed_) {
    throw std::logic_error("a watcher is marked prompt only before the run");
  }
  if (id >= sources_.size() ||
      sources_[id].registration.kind != SourceKind::WATCHER) {
    throw std::invalid_argument("only a watcher can be prompt");
  }
  sources_[id].prompt = true;
}

bool EventLoopCore::prompt(std::uint16_t id) const {
  return id < sources_.size() && sources_[id].prompt;
}

void EventLoopCore::record_operation(EventKind kind, std::uint16_t id,
                                     MonotonicTime deadline, Duration period) {
  if (recorder_ops_ == nullptr) {
    return;
  }
  Context operation = context_;
  operation.kind = kind;
  operation.source_id = id;
  operation.event_time = deadline;
  operation.sequence = static_cast<std::uint64_t>(period.count());
  operation.dropped = 0;
  recorder_ops_->dispatch(recorder_ptr_, operation, {});
}

void EventLoopCore::arm_scheduled_timer(Scheduler& scheduler, std::uint16_t id,
                                        MonotonicTime deadline,
                                        Duration period) {
  const bool record = timer_change_is_recorded(id, true, deadline, period);
  scheduler.schedule(id, deadline, period);
  if (record) {
    record_operation(EventKind::ARM_TIMER, id, deadline, period);
  }
}

void EventLoopCore::disarm_scheduled_timer(Scheduler& scheduler,
                                           std::uint16_t id) {
  const bool record = timer_change_is_recorded(id, false, {}, {});
  scheduler.disable(id);
  if (record) {
    record_operation(EventKind::DISARM_TIMER, id);
  }
}

bool EventLoopCore::timer_change_is_recorded(std::uint16_t id, bool armed,
                                             MonotonicTime deadline,
                                             Duration period) {
  // A change while the loop is running and not dispatching comes from another
  // thread; reject before touching the single-threaded scheduler.
  if (in_run_ && !in_dispatch()) {
    throw std::logic_error(
        "timer changes while the loop is running require a loop callback");
  }
  if (id >= manifest_.size() || manifest_[id].kind != SourceKind::TIMER) {
    throw std::invalid_argument("invalid timer id");
  }
  if (period < Duration::zero()) {
    throw std::invalid_argument("timer period must not be negative");
  }
  if (in_dispatch()) {
    return true;
  }

  if (!registration_closed_) {
    // Stored relative to the loop's origin so record and replay manifests
    // agree regardless of machine boot time.
    auto& reg = manifest_[id];
    reg.armed = armed;
    reg.offset_ns = armed ? (deadline - start_time_).count() : 0;
    reg.period_ns = armed ? period.count() : 0;
  }
  return false;
}

void EventLoopCore::set_start_time(MonotonicTime start) {
  if (registration_closed_) {
    throw std::logic_error("the loop origin is fixed once the run starts");
  }
  start_time_ = start;
}

void EventLoopCore::begin_run() {
  if (registration_closed_) {
    throw std::logic_error("event loop cannot be restarted");
  }
  const MonotonicTime start = start_time_;
  registration_closed_ = true;

  // Sized from the finished manifest and never resized, so a reporting thread's
  // pointer stays valid for the whole run.
  counters_ = std::make_unique<SourceCounters[]>(manifest_.size());

  dispatch_index_.store(0, std::memory_order_relaxed);
  running_ = true;
  context_ = Context{};
  if (recorder_ops_ != nullptr) {
    recorder_ops_->start(recorder_ptr_, manifest_, start);
  }
}

void EventLoopCore::end_run(MonotonicTime now) {
  running_ = false;

  Context exit_context{};
  exit_context.kind = EventKind::EXIT;
  exit_context.dispatch_index = next_dispatch_index();
  exit_context.event_time = now;
  exit_context.now = now;

  if (recorder_ops_ != nullptr) {
    recorder_ops_->finish(recorder_ptr_, exit_context);
    recorder_ops_->flush(recorder_ptr_);
  }
  context_ = Context{};
}

void EventLoopCore::dispatch_timer(std::uint16_t id, MonotonicTime deadline,
                                   MonotonicTime now, std::uint64_t cycles) {
  Context context{};
  context.kind = EventKind::TIMER;
  context.source_id = id;
  context.dispatch_index = next_dispatch_index();
  context.event_time = deadline;
  context.now = now;
  context.sequence = cycles;

  // Counters only: the log already holds `cycles` as the firing's sequence.
  if (cycles > 1) {
    const std::uint64_t missed = cycles - 1;
    count_dropped(id, missed);
    count_timer_overrun(id, missed);
  }
  invoke(context, std::span<const std::byte>{});
}

void EventLoopCore::dispatch_message(std::uint16_t id, MonotonicTime event_time,
                                     MonotonicTime now, std::uint64_t sequence,
                                     std::uint64_t dropped,
                                     std::span<const std::byte> payload,
                                     MonotonicTime publish_time) {
  Context context{};
  context.kind = EventKind::MESSAGE;
  context.source_id = id;
  context.dispatch_index = next_dispatch_index();
  context.event_time = event_time;
  context.now = now;
  context.publish_time = publish_time;
  context.sequence = sequence;
  context.dropped = dropped;

  invoke(context, payload);
}

void EventLoopCore::count_dropped(std::uint16_t id, std::uint64_t count) {
  if (SourceCounters* counters = counter(id)) {
    counters->dropped.fetch_add(count, std::memory_order_relaxed);
  }
}

void EventLoopCore::count_timer_overrun(std::uint16_t id, std::uint64_t count) {
  if (SourceCounters* counters = counter(id)) {
    counters->timer_overrun_count.fetch_add(count, std::memory_order_relaxed);
  }
}

std::uint64_t EventLoopCore::count_rejoin_failure(std::uint16_t id) {
  if (SourceCounters* counters = counter(id)) {
    return counters->rejoin_failures.fetch_add(1, std::memory_order_relaxed) +
           1;
  }
  return 0;
}

bool EventLoopCore::finish_send(std::uint16_t id,
                                std::span<const std::byte> bytes,
                                SendOutcome outcome) {
  if (recorder_ops_ != nullptr) {
    recorder_ops_->send(recorder_ptr_, context_, id, bytes,
                        static_cast<std::uint32_t>(outcome.status),
                        outcome.sequence);
  }
  return finish_send_unlogged(id, outcome, context_.now);
}

bool EventLoopCore::finish_send_at(std::uint16_t id,
                                   std::span<const std::byte> bytes,
                                   SendOutcome outcome,
                                   MonotonicTime /*publish_time*/,
                                   MonotonicTime now) {
  if (!in_dispatch()) {
    return finish_send_unlogged(id, outcome, now);
  }
  return finish_send(id, bytes, outcome);
}

bool EventLoopCore::finish_send_unlogged(std::uint16_t id, SendOutcome outcome,
                                         MonotonicTime now) {
  if (SourceCounters* counters = counter(id)) {
    if (outcome.status == SendStatus::OK) {
      counters->events.fetch_add(1, std::memory_order_relaxed);
      counters->sequence.store(outcome.sequence, std::memory_order_relaxed);
      counters->last_now_ns.store(now.nanos(), std::memory_order_relaxed);
    } else {
      counters->dropped.fetch_add(1, std::memory_order_relaxed);
    }
  }
  return outcome.status == SendStatus::OK;
}

bool EventLoopCore::can_record_read(std::uint16_t source_id) const {
  return in_dispatch() && source_id < manifest_.size() &&
         manifest_[source_id].kind == SourceKind::WATCHER;
}

void EventLoopCore::record_read_entry(std::uint16_t source_id,
                                      MonotonicTime now,
                                      MonotonicTime publish_time,
                                      std::uint64_t sequence) {
  if (recorder_ops_ == nullptr) {
    return;
  }
  Context read = context_;
  read.kind = EventKind::READ;
  read.source_id = source_id;
  read.now = now;
  read.publish_time = publish_time;
  read.sequence = sequence;
  read.dropped = 0;
  recorder_ops_->dispatch(recorder_ptr_, read, {});
}

std::uint16_t EventLoopCore::add_source_entry(
    SourceKind kind, std::string_view name, std::uint32_t message_bytes,
    std::uint32_t alignment, const schema::Identity& schema, Thunk callback,
    bool latest_only) {
  if (registration_closed_) {
    throw RegistrationError("event sources must be registered before run(): '" +
                            std::string{name} + "'");
  }

  if (sources_.size() >= MAX_SOURCES) {
    throw RegistrationError("too many event sources");
  }

  if (name.size() > MAX_SOURCE_NAME) {
    throw RegistrationError("source name longer than " +
                            std::to_string(MAX_SOURCE_NAME) + " characters: '" +
                            std::string{name} + "'");
  }

  if (kind != SourceKind::TIMER &&
      (schema.name.empty() || schema.name.size() > schema::kMaxSchemaName)) {
    throw RegistrationError("topic '" + std::string{name} +
                            "' needs a schema name of 1 to " +
                            std::to_string(schema::kMaxSchemaName) +
                            " characters, got '" + schema.name + "'");
  }

  Registration registration{};
  registration.id = static_cast<std::uint16_t>(sources_.size());
  registration.kind = kind;
  registration.name = std::string{name};
  registration.message_bytes = message_bytes;
  registration.alignment = alignment;
  registration.schema = schema;

  Source source{};
  source.registration = registration;
  source.callback = callback;
  source.latest_only =
      kind == SourceKind::WATCHER && (latest_only || !callback.valid());
  source.buffer.resize(message_bytes);

  sources_.push_back(std::move(source));
  manifest_.push_back(std::move(registration));
  return manifest_.back().id;
}

void EventLoopCore::pop_last_source() {
  manifest_.pop_back();
  sources_.pop_back();
}

void EventLoopCore::invoke(const Context& context,
                           std::span<const std::byte> payload) {
  // The dispatch record is written before the handler runs so that the sends
  // it performs are ordered after their parent in the log.
  struct DispatchScope {
    EventLoopCore& loop;
    EventLoopCore* previous;
    ~DispatchScope() {
      active_loop_ = previous;
      loop.context_ = Context{};
    }
  } scope{*this, active_loop_};
  active_loop_ = this;
  context_ = context;
  if (recorder_ops_ != nullptr) {
    recorder_ops_->dispatch(recorder_ptr_, context, payload);
  }

  SourceCounters* const counters = counter(context.source_id);
  if (counters != nullptr) {
    const std::int64_t latency = context.latency().count();
    counters->events.fetch_add(1, std::memory_order_relaxed);
    counters->sequence.store(context.sequence, std::memory_order_relaxed);
    counters->last_now_ns.store(context.now.nanos(), std::memory_order_relaxed);
    counters->last_latency_ns.store(latency, std::memory_order_relaxed);
    if (latency > counters->max_latency_ns.load(std::memory_order_relaxed)) {
      counters->max_latency_ns.store(latency, std::memory_order_relaxed);
    }
    if (context.dropped != 0) {
      counters->dropped.fetch_add(context.dropped, std::memory_order_relaxed);
    }
  }

  const Thunk& callback = sources_[context.source_id].callback;
  if (callback.valid()) {
    callback(context, payload);
    if (counters != nullptr && clock_now_ != nullptr) {
      const std::int64_t exec_ns = std::max<std::int64_t>(
          0, (clock_now_(clock_ptr_) - context.now).count());
      counters->last_exec_ns.store(exec_ns, std::memory_order_relaxed);
      if (exec_ns > counters->max_exec_ns.load(std::memory_order_relaxed)) {
        counters->max_exec_ns.store(exec_ns, std::memory_order_relaxed);
      }
    }
  }

  context_ = Context{};
}

SourceCounters* EventLoopCore::counter(std::uint16_t id) {
  if (!counters_ || id >= manifest_.size()) {
    return nullptr;
  }
  return &counters_[id];
}

std::uint64_t EventLoopCore::next_dispatch_index() {
  // Plain load/store pair, not fetch_add: one writer needs no locked RMW.
  const std::uint64_t next =
      dispatch_index_.load(std::memory_order_relaxed) + 1;
  dispatch_index_.store(next, std::memory_order_relaxed);
  if (auto* observer = dispatch_observer_.load(std::memory_order_acquire)) {
    observer->on_dispatch_count(next);
  }
  return next;
}

}  // namespace talos::event
