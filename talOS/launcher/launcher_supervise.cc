// Supervision event loop, two-phase shutdown, restart dispatch, wake
// scheduling, and session-file worker plumbing for Launcher.

#ifndef _WIN32
#include <sys/wait.h>
#endif

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/os/poller.h"
#include "talOS/introspection/registry.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_internal.h"
#include "talOS/launcher/service_notifier.h"
#include "talOS/process/process.h"

namespace talos::launcher {
namespace {

// Minimum interval between repeated registry-attach error logs while the
// launcher is waiting for the node registry to become attachable.
constexpr std::chrono::seconds kRegistryErrorLogInterval{5};

// Whether any non-observer member other than `self` is still live -- running
// or awaiting a restart -- without having exited 0. A clean exit's restart
// that falls due when none is would only rerun a roster whose every member has
// already completed, so it is dropped.
bool RosterContinues(const std::vector<NodeProcessInfo>& procs,
                     const std::vector<internal::NodeLaunch>& launches,
                     std::size_t self) {
  for (std::size_t j = 0; j < procs.size(); ++j) {
    if (j == self || launches[j].traits.observer) continue;
    if (procs[j].pid > 0 && !procs[j].exited) return true;
    if (launches[j].restart.last_exit_clean()) continue;
    if (launches[j].restart.pending()) return true;
  }
  return false;
}

}  // namespace

std::string_view RunEndReason(std::string_view kill_reason, bool stopping,
                              int status) {
  const bool clean =
      ProcessExitedNormally(status) && ProcessExitCode(status) == 0;
  const int signal = ProcessSignaled(status) ? ProcessTermSignal(status) : 0;
  if (kill_reason.empty() && !stopping) return clean ? kRunExit : kRunCrash;
  if (!kill_reason.empty() && kill_reason != kRunStop &&
      kill_reason != kRunStopTimeout)
    return kill_reason;
  if (kill_reason == kRunStopTimeout && signal == SIGKILL)
    return kRunStopTimeout;
  return clean || signal == SIGINT || signal == SIGTERM ? kRunStop : kRunCrash;
}

bool EndedByOwnStopSignal(std::string_view kill_reason, int status) {
  return (kill_reason == kRunStop || kill_reason == kRunStopTimeout) &&
         ProcessSignaled(status) && ProcessTermSignal(status) == kStopSignal;
}

SupervisionTime NextSupervisionWake(const SupervisionWakeInputs& inputs) {
  SupervisionTime wake = SupervisionTime::max();
  const auto due = [&wake](SupervisionTime at) { wake = std::min(wake, at); };
  // The pass's WATCHDOG=1 went out at about `now`.
  if (inputs.watchdog) {
    due(ServiceNotifier::NextDeadline(inputs.now, *inputs.watchdog));
  }
  if (inputs.next_lock_refresh) due(*inputs.next_lock_refresh);
  if (inputs.stop_phase == SupervisionStopPhase::kBridge) {
    if (!inputs.bridge_killed && inputs.now < inputs.bridge_stop_deadline) {
      due(std::min(inputs.bridge_stop_deadline,
                   inputs.now + kBridgeQuiescePoll));
    }
  } else if (inputs.stop_phase == SupervisionStopPhase::kAllSignaled) {
    // Once passed, its SIGKILLs are sent; the exits they cause wake it.
    if (inputs.now < inputs.shutdown_deadline) due(inputs.shutdown_deadline);
  } else {
    due(inputs.session_deadline);
    if (inputs.sim_schedule_polling) due(inputs.now + kSimScheduleStartPoll);
    if (inputs.bridge_protocol_polling) due(inputs.now + kBridgeProtocolPoll);
    for (const SupervisionTime next_look : inputs.member_next_looks) {
      due(next_look);
    }
  }
  for (const SupervisionTime due_at : inputs.pending_restarts) {
    due(due_at);
  }
  if (inputs.settle_deadline) due(*inputs.settle_deadline);
  return wake;
}

// Hands `job` to the session file thread (SessionFileWorker::Post), which
// replaces a pending job of the same kind and member; never waits. Its
// result reaches the manifest and the console through ApplySessionFiles.
void Launcher::PostSessionFile(SessionFileJob kind, std::size_t member,
                               SessionFileWorker::Job job) {
  if (session_files_) session_files_->Post(kind, member, std::move(job));
}

// Records what the session file thread's finished jobs found (Take): its
// lines on stdout and stderr, a member's log_capped, the lock flags in
// `manifest` and session_manifest_. Returns whether the manifest changed.
bool Launcher::ApplySessionFiles(SessionManifest& manifest,
                                 std::vector<NodeProcessInfo>& procs) {
  if (!session_files_) return false;
  bool changed = false;
  for (const SessionFileResult& result : session_files_->Take()) {
    if (!result.notice.empty()) ConsoleLine(std::cout) << result.notice;
    if (!result.warning.empty()) ConsoleLine(std::cerr) << result.warning;
    if (result.log_capped && result.member < procs.size() &&
        !procs[result.member].log_capped) {
      procs[result.member].log_capped = true;
      changed = true;
    }
    if (result.session_lock_lost) {
      manifest.session_lock_lost = true;
      session_manifest_.session_lock_lost = true;
      changed = true;
    }
    if (result.directory_lock_retaken) {
      manifest.directory_lock_retaken = true;
      session_manifest_.directory_lock_retaken = true;
      changed = true;
    }
    if (result.directory_lock_lost) {
      manifest.directory_lock_lost = true;
      session_manifest_.directory_lock_lost = true;
      changed = true;
    }
  }
  return changed;
}

// Waits until every node has exited, SIGINTing them all once on a signal or
// at the deadline. Every member (observers included) runs through this single
// supervision loop via MemberTraits: a crashed node restarts per
// supervision_policy.h without blocking the loop; a settling observer and its
// pending restart do not hold the session open. Between passes it sleeps until
// the earliest deadline a pass decides on, woken at once by a child's exit
// or a stop signal (SupervisionWakeup; README "Supervision passes").
void Launcher::Supervise(SessionManifest& manifest,
                         std::vector<NodeProcessInfo>& procs,
                         std::vector<internal::NodeLaunch>& launches,
                         std::optional<std::size_t> sim_gateway_index,
                         internal::BridgeStatusObserver* status_observer,
                         std::chrono::steady_clock::time_point deadline) {
  using StopPhase = SupervisionStopPhase;
  StopPhase stop_phase = StopPhase::kNone;
  bool bridge_killed = false;
  bool sim_schedule_done = !sim_gateway_index.has_value();
  auto bridge_stop_deadline = std::chrono::steady_clock::time_point::max();
  auto shutdown_deadline = std::chrono::steady_clock::time_point::max();
  std::optional<introspect::RegistryMapping> registry;
  bool registry_attach_failed = false;
  auto last_registry_error_log = SupervisionTime::min();
  std::vector<SupervisionTime> member_next_looks;
  std::vector<SupervisionTime> pending_restarts;
  member_next_looks.reserve(procs.size());
  pending_restarts.reserve(procs.size());
  // Every first run's liveness counts from here, not its spawn.
  const auto started = options_.supervision_clock();
  for (auto& launch : launches) launch.NewRun(started);
  ServiceNotifier notifier;
  const auto watchdog = notifier.watchdog_interval();
  // A pass starts as soon as a child exits or a stop signal arrives.
  const SupervisionWakeup wakeup;
  notifier.Send("READY=1");
  auto next_lock_refresh = std::chrono::steady_clock::time_point::min();
  const bool refreshes_locks =
      session_lock_ != nullptr || session_directory_ != nullptr;
  // Only the session file thread's refreshes touch it, one at a time.
  const auto lock_refresh_state =
      std::make_shared<internal::LockRefreshState>();
  for (;;) {
    notifier.Send("WATCHDOG=1");
    const auto now = options_.supervision_clock();
    const bool past_deadline = now >= deadline;
    const bool stopping = process::stop_requested.load() ||
                          stop_phase != StopPhase::kNone || past_deadline;
    // A stop signal can land after `stopping` was sampled: systemctl stop
    // signals the launcher and then every node, so a node killed by it can
    // be reaped in this pass. Restart decisions read the flag again, so
    // once shutdown starts nothing is restarted.
    const auto stop_arrived = [&] {
      return stopping || process::stop_requested.load() || endpoints_refused_;
    };
    // A pass posts at most one manifest version, after its restarts (see
    // the post below).
    bool manifest_changed = ApplySessionFiles(manifest, procs);
    if (refreshes_locks && now >= next_lock_refresh) {
      next_lock_refresh = now + kLockFileRefresh;
      // Its flock can wait without end on a network log root: the session
      // file thread waits for it, with what it shares, not this loop.
      PostSessionFile(
          SessionFileJob::kLockRefresh, 0,
          [session_lock = session_lock_, session_directory = session_directory_,
           lock = options_.lock_session_directory, state = lock_refresh_state] {
            const internal::LockRefresh refresh = internal::RefreshSessionLocks(
                session_lock.get(), session_directory.get(), lock, *state);
            SessionFileResult result;
            result.session_lock_lost = refresh.session_lock_lost;
            result.directory_lock_retaken = refresh.directory_lock_retaken;
            result.directory_lock_lost = refresh.directory_lock_lost;
            result.warning = refresh.lines;
            return result;
          });
    }
    // Read-only, the attach takes no lock (RegistryMapping): no node can
    // stall this loop, and with it the service watchdog.
    if (!registry) {
      try {
        registry.emplace(introspect::kRegistryPath, true);
        if (registry_attach_failed) {
          registry_attach_failed = false;
          ConsoleLine(std::cerr)
              << "[launcher] reattached to node registry; resuming liveness "
                 "supervision\n";
          const auto attached_at = options_.supervision_clock();
          for (std::size_t i = 0; i < procs.size(); ++i) {
            if (procs[i].pid > 0 && !procs[i].exited &&
                !launches[i].heartbeat_killed) {
              launches[i].liveness.DeferLiveness(attached_at);
            }
          }
        }
      } catch (const std::runtime_error& e) {
        // Run prepared it before any node started (PrepareRegistry); this
        // read-only attach never creates it. Left empty, the next pass
        // retries the attach while stall-SIGKILL enforcement is held.
        registry.reset();
        const bool first_failure = !registry_attach_failed;
        registry_attach_failed = true;
        if (first_failure ||
            now - last_registry_error_log >= kRegistryErrorLogInterval) {
          last_registry_error_log = now;
          ConsoleLine(std::cerr)
              << "[launcher] error: cannot attach to node registry ("
              << e.what()
              << "); holding stall-SIGKILL enforcement until registry "
                 "attaches\n";
        }
      }
    }
    for (std::size_t i = 0; i < procs.size(); ++i) {
      auto& proc = procs[i];
      auto& launch = launches[i];
      if (proc.pid <= 0 || proc.exited) continue;
      if (!stopping && !launch.heartbeat_killed) {
        if (registry) {
          if (WatchRun(i, proc, launch, &*registry, status_observer)) {
            manifest_changed = true;
          }
        } else {
          // Never SIGKILL supervised nodes as heartbeat_missing just because
          // the launcher itself failed to attach to the registry.
          CheckBridgeProtocol(proc, launch, status_observer);
          launch.liveness.DeferLiveness(now);
        }
      }
      int status = 0;
      if (WaitProcess(proc.pid, &status, /*no_hang=*/true) != proc.pid)
        continue;
      FinishProcessGroup(proc.pid);
      CheckBridgeProtocol(proc, launch, status_observer);
      // The run's counts as it ended, before EndRun closes the run. Observers
      // report no delivery-loss or event-log counts.
      if (registry && !launch.traits.observer) {
        uint32_t flags = 0;
        if (const auto loss = internal::FinalDeliveryCounts(
                *registry, proc.pid, options_.session_id,
                launch.spawned_monotonic_ns, flags)) {
          proc.RecordDeliveryLoss(*loss);
          // A run that ended before a supervision pass saw its row's event
          // log flags (one killed during a gap) or late realtime refusal is
          // marked from them here.
          NoteRecording(i, proc, launch, flags);
          NoteRealtime(proc, launch, flags);
        }
      }
      proc.exited = true;
      proc.exit_code =
          ProcessExitedNormally(status) ? ProcessExitCode(status) : -1;
      proc.exit_signal =
          ProcessSignaled(status) ? ProcessTermSignal(status) : 0;
      manifest_changed = true;
      const bool clean =
          ProcessExitedNormally(status) && ProcessExitCode(status) == 0;
      // Read only from the launcher's own record of what it sent, never
      // from the stop flag: a stop signal from elsewhere that ended the run
      // first is not the session's (EndedByOwnStopSignal). Recorded in the
      // run, which the exit status reads too (exit_not_counted).
      proc.EndRun(RunEndReason(launch.kill_reason, stop_arrived(), status),
                  EndedByOwnStopSignal(launch.kill_reason, status));
      launch.settled = launch.traits.settle_interval <= std::chrono::seconds{0};
      launch.studio_port_observed = false;
      launch.studio_port_announced = false;
      if (launch.traits.observer) {
        const bool treat_clean = clean && !launch.traits.restart_on_clean_exit;
        if (!stop_arrived() && !treat_clean) {
          HandleObserverFailure(
              proc, launch, proc.name + " exited (" + ExitReason(status) + ")",
              now);
          continue;
        }
        ConsoleLine(std::cout)
            << "[launcher] Process " << proc.name << " (pid " << proc.pid
            << ") exited (" << ExitReason(status) << ")\n";
        continue;
      }
      launch.restart.RunEnded(clean);
      if (!launch.endpoints_stopped &&
          ShouldRestartNode(clean, launch.restart.critical(),
                            restart_limits_.max_restarts, stop_arrived())) {
        const bool was_crash_loop = launch.restart.crash_loop();
        const auto delay = ScheduleRestart(proc, launch, now);
        if (launch.restart.crash_loop() && !was_crash_loop) {
          ConsoleLine(std::cerr)
              << "[launcher] warning: critical member " << proc.name
              << " entered crash loop (" << launch.restart.recent_restarts()
              << " restarts in window); keeping it restartable on backoff\n";
        }
        ConsoleLine(std::cout)
            << "[launcher] " << proc.name << " exited (" << ExitReason(status)
            << "); "
            << (proc.quarantined
                    ? "quarantined; retry"
                    : (launch.restart.crash_loop() ? "crash_loop; restart"
                                                   : "restart"))
            << " " << proc.restart_count + 1 << " in " << delay.count()
            << " ms\n";
        continue;
      }
      ConsoleLine(std::cout)
          << "[launcher] Process " << proc.name << " (pid " << proc.pid
          << ") exited (" << ExitReason(status) << ")\n";
    }
    for (std::size_t i = 0; i < procs.size(); ++i) {
      auto& launch = launches[i];
      if (launch.IsSettling(procs[i]) &&
          now - launch.last_spawn >= launch.traits.settle_interval) {
        launch.settled = true;
        launch.came_up = true;
        if (launch.traits.studio_bridge) {
          AnnounceStudioBridgeStarted(procs[i].pid, launch.studio_http_port,
                                      launch.studio_port_announced);
        }
      }
      if (!launch.restart.pending()) continue;
      // A stopping session ends with the crash as the node's last word.
      if (stop_arrived()) {
        launch.restart.Cancel();
        ShowRestart(procs[i], launch.restart);
        manifest_changed = true;
      } else if (launch.restart.Due(now)) {
        if (launch.restart.last_exit_clean() &&
            !RosterContinues(procs, launches, i)) {
          launch.restart.Cancel();
          ShowRestart(procs[i], launch.restart);
          ConsoleLine(std::cout)
              << "[launcher] " << procs[i].name
              << " finished with the rest of the roster; not "
                 "restarted\n";
        } else {
          Restart(i, procs[i], launch, now, status_observer);
        }
        manifest_changed = true;
      }
    }
    bool sim_schedule_polling = false;
    if (!sim_schedule_done && sim_gateway_index && !stop_arrived()) {
      const auto& gw_proc = procs[*sim_gateway_index];
      const auto& gw_launch = launches[*sim_gateway_index];
      const bool gw_running = gw_proc.pid > 0 && !gw_proc.exited;
      if (!gw_running && !gw_launch.restart.pending()) {
        // sim_gateway exited or failed to spawn with no pending restart: stop
        // waiting and stop the 20 ms schedule-start poll for the rest of the
        // session.
        sim_schedule_done = true;
      } else if (gw_running) {
        bool roster_ready = gw_launch.loop_started;
        bool waiting_for_running_loop = !gw_launch.loop_started;
        for (std::size_t i = 0; i < procs.size(); ++i) {
          if (launches[i].traits.observer) continue;
          if (i == *sim_gateway_index) continue;
          const auto& proc = procs[i];
          const auto& launch = launches[i];
          if (proc.pid > 0 && !proc.exited) {
            if (!launch.loop_started) {
              roster_ready = false;
              waiting_for_running_loop = true;
            }
          } else if (launch.restart.pending() &&
                     !launch.restart.quarantined()) {
            // Exited or unspawned: wait only while a non-quarantined restart is
            // pending, so a finished, unrestartable or quarantined member
            // cannot hold the simulator's schedules forever.
            roster_ready = false;
          }
        }
        if (roster_ready) {
          // Stamped and written by the session file thread: stamped when
          // the job runs, so its time in the queue does not make the
          // simulator's schedule late (it skips what is already past).
          PostSessionFile(
              SessionFileJob::kScheduleStart, 0,
              [path = options_.output_dir + "/" +
                      std::string{kSimScheduleStartFile}] {
                const std::string stamp =
                    std::to_string(event::Poller::now().nanos()) + "\n";
                SessionFileResult result;
                std::string write_error;
                if (WriteFileAtomically(path, stamp, SyncFunction{},
                                        write_error)) {
                  result.notice = "[launcher] Started sim_gateway schedule (" +
                                  path + ")\n";
                } else {
                  result.warning = "[launcher] cannot write " + path + " (" +
                                   write_error +
                                   "); sim_gateway schedule not started\n";
                }
                return result;
              });
          sim_schedule_done = true;
        } else {
          sim_schedule_polling = waiting_for_running_loop;
        }
      }
    }
    // Posted after the pass's restarts: the manifest writer's create in the
    // session directory can stall a restart's fork for tens to hundreds of
    // milliseconds while nodes write to the same disk, and the version posted
    // here carries every change of the pass anyway.
    if (manifest_changed) PersistManifest(procs);

    bool all_done = true;
    for (std::size_t i = 0; i < procs.size(); ++i) {
      const auto& proc = procs[i];
      const auto& launch = launches[i];
      if (launch.restart.pending() && !launch.traits.observer) {
        all_done = false;
        break;
      }
      if (proc.pid <= 0 || proc.exited) continue;
      if (launch.IsSettling(proc)) continue;
      all_done = false;
      break;
    }

    if (all_done) {
      const bool stop_requested = process::stop_requested.load();
      for (std::size_t i = 0; i < procs.size(); ++i) {
        auto& launch = launches[i];
        if (!launch.traits.observer) continue;
        if (launch.restart.pending()) {
          launch.restart.Cancel();
          ShowRestart(procs[i], launch.restart);
        }
        if (launch.IsSettling(procs[i])) {
          FinishSettlingProcess(procs[i]);
        }
        // A session that ended on its deadline or its roster's completion
        // before any run came up never served Studio; a requested stop is no
        // failure.
        if (!stop_requested && !launch.came_up) {
          procs[i].failed = true;
        }
      }
      return;
    }

    // Two-phase shutdown (REQ-OPS-06): stop `hardware_node` first so the
    // bridge sends its shutdown neutral, closes its waits and UDP socket, and
    // stops forwarding before actuator owners exit. Bound quiescence at
    // kBridgeStopTimeout (SIGKILL and wait for reap if hung without quiescing);
    // once `hardware_node` has either exited or marked kFlagQuiesced, signal
    // the remaining members and share kStopTimeout (2 s) with any quiesced
    // bridge still flushing its `.tlog`.
    const auto running_bridge = [&]() -> std::optional<std::size_t> {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (procs[i].name == kHardwareNodeName && procs[i].pid > 0 &&
            !procs[i].exited) {
          return i;
        }
      }
      return std::nullopt;
    };
    const auto bridge_quiesced = [&](std::size_t idx) -> bool {
      if (!registry) return false;
      const auto row = internal::ReadRunRow(
          &*registry, procs[idx].pid, options_.session_id,
          launches[idx].spawned_monotonic_ns,
          [](const introspect::NodeRecord&, uint32_t) { return 0; });
      return row.has_value() && (row->flags & introspect::kFlagQuiesced) != 0;
    };
    const auto signal_remaining = [&](std::optional<std::size_t> skip_idx) {
      stop_phase = StopPhase::kAllSignaled;
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (skip_idx && i == *skip_idx) continue;
        const auto& proc = procs[i];
        if (proc.pid <= 0 || proc.exited) continue;
        // The exit this causes is reaped by a later pass, which reads the
        // kill_reason set here (EndedByOwnStopSignal).
        SignalProcessGroup(proc.pid, kStopSignal);
        if (launches[i].kill_reason.empty()) launches[i].kill_reason = kRunStop;
      }
      shutdown_deadline = options_.supervision_clock() + kStopTimeout;
    };
    if (stop_phase == StopPhase::kNone &&
        (process::stop_requested.load() || past_deadline ||
         endpoints_refused_)) {
      ConsoleLine(std::cout) << "[launcher] Stopping children...\n";
      if (const auto bridge_idx = running_bridge()) {
        stop_phase = StopPhase::kBridge;
        SignalProcessGroup(procs[*bridge_idx].pid, kStopSignal);
        if (launches[*bridge_idx].kill_reason.empty()) {
          launches[*bridge_idx].kill_reason = kRunStop;
        }
        bridge_stop_deadline =
            options_.supervision_clock() + kBridgeStopTimeout;
      } else {
        signal_remaining(std::nullopt);
      }
    } else if (stop_phase == StopPhase::kBridge) {
      const auto bridge_idx = running_bridge();
      if (!bridge_idx || (!bridge_killed && bridge_quiesced(*bridge_idx))) {
        signal_remaining(bridge_idx);
      } else if (!bridge_killed && now >= bridge_stop_deadline) {
        bridge_killed = true;
        SignalProcessGroup(procs[*bridge_idx].pid, SIGKILL);
        if (launches[*bridge_idx].kill_reason == kRunStop) {
          launches[*bridge_idx].kill_reason = kRunStopTimeout;
        }
      }
    }
    if (stop_phase == StopPhase::kAllSignaled && now >= shutdown_deadline) {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        const auto& proc = procs[i];
        if (proc.pid <= 0 || proc.exited) continue;
        SignalProcessGroup(proc.pid, SIGKILL);
        if (launches[i].kill_reason == kRunStop)
          launches[i].kill_reason = kRunStopTimeout;
      }
    }

    // Sleeps until the earliest time a pass has something to decide without
    // an event; a child's exit and a stop signal wake it at once. Every
    // timed decision above must be here, or it waits for an unrelated wake.
    SupervisionWakeInputs wake_inputs;
    wake_inputs.now = now;
    wake_inputs.watchdog = watchdog;
    if (refreshes_locks) wake_inputs.next_lock_refresh = next_lock_refresh;
    wake_inputs.stop_phase = stop_phase;
    wake_inputs.bridge_killed = bridge_killed;
    wake_inputs.bridge_stop_deadline = bridge_stop_deadline;
    wake_inputs.shutdown_deadline = shutdown_deadline;
    wake_inputs.session_deadline = deadline;
    wake_inputs.sim_schedule_polling = sim_schedule_polling;
    if (status_observer != nullptr) {
      for (std::size_t i = 0; i < procs.size(); ++i) {
        if (procs[i].name == kHardwareNodeName && procs[i].pid > 0 &&
            !procs[i].exited && !launches[i].protocol_checked) {
          wake_inputs.bridge_protocol_polling = true;
          break;
        }
      }
    }
    // Each run the next pass watches (WatchRun): its row's next look.
    member_next_looks.clear();
    for (std::size_t i = 0; i < procs.size(); ++i) {
      if (procs[i].pid <= 0 || procs[i].exited || launches[i].heartbeat_killed)
        continue;
      member_next_looks.push_back(
          launches[i].liveness.NextLook(launches[i].limits));
    }
    wake_inputs.member_next_looks = member_next_looks;
    pending_restarts.clear();
    for (const auto& launch : launches) {
      if (launch.restart.pending()) {
        pending_restarts.push_back(launch.restart.due_at());
      }
    }
    wake_inputs.pending_restarts = pending_restarts;
    for (std::size_t i = 0; i < procs.size(); ++i) {
      if (!launches[i].IsSettling(procs[i])) continue;
      const SupervisionTime due =
          launches[i].last_spawn + launches[i].traits.settle_interval;
      wake_inputs.settle_deadline =
          wake_inputs.settle_deadline
              ? std::min(*wake_inputs.settle_deadline, due)
              : due;
    }
    const SupervisionTime wake = NextSupervisionWake(wake_inputs);
    wakeup.Wait(wake == SupervisionTime::max()
                    ? std::chrono::nanoseconds::max()
                    : wake - options_.supervision_clock());
  }
}

}  // namespace talos::launcher
