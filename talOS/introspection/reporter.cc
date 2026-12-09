#include "talOS/introspection/reporter.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <mutex>
#include <stop_token>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"

namespace talos::introspect {

namespace {

// Construction-phase heartbeat cadence: lasts only until start() while the
// launcher's stall check reads heartbeat as progress (bounded by
// kConstructionTimeout).
constexpr std::chrono::milliseconds kConstructionHeartbeatPeriodMs{10};
// Short poll between start() and loop.running() becoming true.
constexpr std::chrono::milliseconds kStartupPollPeriodMs{2};

}  // namespace

Reporter::Reporter(Options options) : options_{std::move(options)} {
  try {
    registration_.emplace(
        NodeRegistration::Identity{
            .name = options_.name,
            .target = options_.target,
            .session_id = options_.session_id,
            .flags = static_cast<std::uint32_t>(
                kFlagConstructing |
                (options_.simulation ? kFlagSimulation : 0u) |
                (options_.replay ? kFlagReplay : 0u))},
        options_.registry_path);
  } catch (const std::exception& e) {
    error_ = e.what();
    std::fprintf(stderr, "%s: node registry unavailable: %s\n",
                 options_.name.c_str(), e.what());
  }
  thread_ = std::jthread{[this](const std::stop_token& stop) {
    process::ConfigureBackgroundThread();
    while (!stop.stop_requested()) {
      if (registration_) registration_->heartbeat();
      pause(stop, kConstructionHeartbeatPeriodMs);
    }
  }};
}

Reporter::~Reporter() {
  stop();
  detach();
}

void Reporter::stop() {
  thread_.request_stop();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void Reporter::set_realtime(const process::RealtimeOutcome& outcome) {
  if (registration_) registration_->set_realtime(outcome);
}

NodeRegistration::FlagsWord Reporter::row_flags() {
  return registration_ ? registration_->flags_word()
                       : NodeRegistration::FlagsWord{};
}

void Reporter::ProgressObserver::on_dispatch_count(
    std::uint64_t count) noexcept {
  registration->set_dispatch_count(count);
}

void Reporter::start_with_view(LoopView loop) {
  stop();
  detach();
  if (registration_) {
    progress_.registration = &*registration_;
    loop.set_dispatch_observer(loop.instance, &progress_);
    detach_ = [loop] { loop.set_dispatch_observer(loop.instance, nullptr); };
  }
  thread_ = std::jthread{
      [this, loop](const std::stop_token& stop) { run(loop, stop); }};
}

void Reporter::run(LoopView loop, const std::stop_token& stop) {
  process::ConfigureBackgroundThread();
  // The loop publishes its counters array before it stores running(), so a
  // visible `true` means the manifest is frozen and the counters exist.
  while (!stop.stop_requested() && !loop.running(loop.instance)) {
    pause(stop, kStartupPollPeriodMs);
    if (registration_) registration_->heartbeat();
  }
  if (stop.stop_requested()) return;

  if (!registration_) return;
  NodeRegistration& registration = *registration_;

  // The loop's own sources first, keeping their ids, then anything the node
  // owns outside the loop.
  event::Manifest manifest = loop.manifest(loop.instance);
  loop_sources_ = manifest.size();
  for (const ExtraSource& extra : options_.extra) {
    manifest.push_back({
        .id = static_cast<std::uint16_t>(manifest.size()),
        .kind = extra.kind,
        .name = extra.name,
        .message_bytes = extra.message_bytes,
        .alignment = extra.alignment,
    });
  }

  // Attributes from both places a node can declare one: by topic name or
  // source id for loop sources, and inline on extra sources (scoped by
  // manifest source id so flags never smear onto a loop source sharing the
  // same topic name).
  std::vector<EndpointAttribute> endpoints = options_.endpoints;
  for (std::size_t i = 0; i < options_.extra.size(); ++i) {
    const ExtraSource& extra = options_.extra[i];
    if (extra.flags != 0) {
      endpoints.push_back({extra.name, extra.flags,
                           static_cast<std::uint32_t>(loop_sources_ + i)});
    }
  }

  registration.publish(manifest, endpoints, loop.source_flags(loop.instance));
  registration.publish_selections(options_.selections);
  registration.activate();
  published_.store(true, std::memory_order_release);

  // One wait per refresh; stop() wakes the wait immediately on loop exit.
  while (!stop.stop_requested() && loop.running(loop.instance)) {
    sample(loop, registration);
    pause(stop, options_.period);
  }

  // Final sample so the last cycle's counts are not lost on exit.
  sample(loop, registration);
}

void Reporter::sample(LoopView loop, NodeRegistration& registration) {
  // One full sample. Dispatch count is stored by the loop thread itself
  // (ProgressObserver).
  registration.begin_sample();
  registration.heartbeat();
  if (options_.copy_recording) {
    if (const auto rec = loop.recording(loop.instance)) {
      registration.set_recording(rec->failed, rec->capped, rec->gap);
    }
  }

  loop.sample_sources(loop.instance, registration);

  for (std::size_t i = 0; i < options_.extra.size(); ++i) {
    const ExtraSource& extra = options_.extra[i];
    const std::uint64_t events = extra.events ? extra.events() : 0;
    registration.set_source(static_cast<std::uint32_t>(loop_sources_ + i),
                            events, extra.dropped ? extra.dropped() : 0, events,
                            /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                            /*max_latency_ns=*/0);
  }

  if (const auto loss = loop.wake_loss(loop.instance)) {
    std::uint64_t wake_failures = loss->wake_failures;
    for (const ExtraSource& extra : options_.extra) {
      if (extra.wake_failures) wake_failures += extra.wake_failures();
    }
    registration.set_wake_loss(wake_failures, loss->stalled_arms,
                               loss->wake_fallbacks);
  }

  for (std::size_t i = 0; i < options_.selections.size(); ++i) {
    const Selection& selection = options_.selections[i];
    registration.set_selected(static_cast<std::uint32_t>(i),
                              selection.selected ? selection.selected() : -1);
  }
  registration.set_outputs_held(options_.outputs_held &&
                                options_.outputs_held());
  if (memory::LateLockRefused()) {
    registration.note_realtime_refused(process::kStepRingLock);
  }
  registration.end_sample();
}

void Reporter::detach() {
  if (detach_) std::exchange(detach_, nullptr)();
}

void Reporter::pause(const std::stop_token& stop,
                     std::chrono::milliseconds period) {
  std::unique_lock lock{pause_mutex_};
  pause_.wait_for(lock, stop, period, [] { return false; });
  wakeups_.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace talos::introspect
