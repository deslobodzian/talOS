#include <App.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

#include "studio/bridge/bridge_internal.h"
#include "studio/bridge/telemetry.h"
#include "studio/http/bounded_file.h"
#include "studio/http/static_files.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/process.h"

// uSockets' callback poll (`us_internal_callback_t`, POLL_TYPE_CALLBACK): how
// its own timers and UDP sockets put a descriptor in the loop. Its public API
// has no other way to watch a descriptor it did not open.
extern "C" {
#include "internal/internal.h"
}
#if defined(_MSC_VER) && defined(alignas)
#undef alignas
#endif

namespace {

namespace fs = std::filesystem;
using studio::bridge_internal::Bridge;
using studio::bridge_internal::BridgeCliOptions;
using studio::bridge_internal::ClaimRegistration;
using studio::bridge_internal::ConfigureBridge;
using studio::bridge_internal::kDefaultHttpPort;
using studio::bridge_internal::kMaxManifestBytes;
using studio::bridge_internal::LoopbackPortHeld;
using studio::bridge_internal::MaybeHandleDescribe;
using studio::bridge_internal::MissingPage;
using studio::bridge_internal::ParseBridgeCli;
using studio::bridge_internal::ParsePort;
using studio::bridge_internal::RegisterRoutes;
using studio::http::LinkedOut;

// Puts `fd` in the uSockets loop as a callback poll that runs `on_ready`
// while it is readable, leaving the descriptor for the caller to drain. The
// poll's extension holds `user`.
us_poll_t* WatchReadable(us_loop_t* loop, int fd, void* user,
                         void (*on_ready)(us_internal_callback_t*)) {
  auto* poll =
      us_create_poll(loop, 0, sizeof(us_internal_callback_t) + sizeof(user));
  if (poll == nullptr) {
    throw std::runtime_error("event poll allocation failed");
  }
#ifdef _WIN32
  const auto native_fd = static_cast<LIBUS_SOCKET_DESCRIPTOR>(
      static_cast<std::uintptr_t>(static_cast<unsigned int>(fd)));
#else
  const LIBUS_SOCKET_DESCRIPTOR native_fd = fd;
#endif
  us_poll_init(poll, native_fd, POLL_TYPE_CALLBACK);
  auto* callback = reinterpret_cast<us_internal_callback_t*>(poll);
  callback->loop = loop;
  callback->cb_expects_the_loop = 0;
  callback->leave_poll_ready = 1;
  callback->cb = on_ready;
  const auto bytes = std::bit_cast<std::array<std::byte, sizeof(user)>>(user);
  std::memcpy(callback + 1, bytes.data(), bytes.size());
  us_poll_start(poll, loop, LIBUS_SOCKET_READABLE);
  return poll;
}

// The `user` WatchReadable stored with the poll.
template <class T>
T* WatchedUser(us_internal_callback_t* callback) {
  std::array<std::byte, sizeof(void*)> bytes{};
  std::memcpy(bytes.data(), callback + 1, bytes.size());
  return static_cast<T*>(std::bit_cast<void*>(bytes));
}

}  // namespace

int main(int argc, char** argv) try {
  if (const auto describe_rc = MaybeHandleDescribe(argc, argv)) {
    return *describe_rc;
  }
  const auto parsed = ParseBridgeCli(argc, argv);
  if (!parsed) return 2;
  const BridgeCliOptions& options = *parsed;

  // SIGINT and SIGTERM request a stop and make the stop pipe readable; the
  // loop watches it, so a stop wakes the loop wherever it waits.
  talos::process::InstallStopHandlers();

  // The declared graph: what the launcher probed with `--describe` before it
  // spawned anything. Served verbatim and never parsed.
  std::string declared_json;
  if (!options.declared_path.empty()) {
    auto read =
        studio::http::ReadBoundedFile(options.declared_path, kMaxManifestBytes);
    if (read.status == studio::http::BoundedFileStatus::kOk) {
      declared_json = std::move(read.body);
    } else {
      std::cerr << "declared graph unreadable at " << options.declared_path
                << "; /declared.json will report it absent\n";
    }
  }

  std::string missing_pages;
  constexpr std::array<std::string_view, 2> kPages{"index.html", "drive.html"};
  for (const std::string_view page : kPages) {
    if (!LinkedOut(options.webroot, page).empty()) {
      std::cerr << MissingPage(options.webroot, page);
    } else if (std::error_code absent;
               !fs::is_regular_file(options.webroot / page, absent)) {
      missing_pages +=
          (missing_pages.empty() ? "" : " or ") + std::string(page);
    }
  }
  if (!missing_pages.empty()) {
    std::cerr << MissingPage(options.webroot, missing_pages);
  }

  Bridge bridge;
  ConfigureBridge(bridge, options);
  bridge.disabled_writes.SetExternalRegistrySync(true);

  uWS::App app;
  RegisterRoutes(app, bridge, options, declared_json);

  // Exclusive: uSockets otherwise sets SO_REUSEPORT, and a second bridge of
  // the same user on this port (a developer's ./sim.sh on the robot
  // computer) would listen beside this one, the kernel splitting /drive
  // connections between two sessions. SO_REUSEADDR stays, so a restart
  // rebinds while the dead run's connections linger in TIME_WAIT.
  // Port 0 asks the OS for a free port; the bound port is reported on stdout
  // once listening, so a test never hands the bridge a port it closed first.
  const int http_port =
      options.port_arg.empty() ? kDefaultHttpPort : ParsePort(options.port_arg);
  const bool wildcard_host = options.listen_host.empty() ||
                             options.listen_host == "0.0.0.0" ||
                             options.listen_host == "::";
  if (wildcard_host && http_port != 0 && LoopbackPortHeld(http_port)) {
    throw std::runtime_error("cannot listen on port " +
                             std::to_string(http_port) +
                             " (another process holds it?)");
  }
  bool listening = false;
  const auto on_listen = [&](auto* token) {
    listening = token != nullptr;
    bridge.listener = token;
  };
  if (options.listen_host.empty()) {
    app.listen(http_port, LIBUS_LISTEN_EXCLUSIVE_PORT, on_listen);
  } else {
    app.listen(options.listen_host, http_port, LIBUS_LISTEN_EXCLUSIVE_PORT,
               on_listen);
  }
  if (!listening) {
    throw std::runtime_error("cannot listen on port " +
                             std::to_string(http_port) +
                             " (another process holds it?)");
  }
  bridge.bound_port = static_cast<std::uint16_t>(
      us_socket_local_port(0, reinterpret_cast<us_socket_t*>(bridge.listener)));
  bridge.listen_host = options.listen_host;
  bridge.loopback_listen =
      options.listen_host == "127.0.0.1" || options.listen_host == "::1" ||
      options.listen_host == "[::1]" || options.listen_host == "localhost";

  ClaimRegistration(bridge, options.simulation);

  // Best effort, last before entering the loop: runs at LoopTier::kObserver
  // (SCHED_FIFO 40 on Linux, QOS_CLASS_USER_INTERACTIVE on macOS) unless --sim
  // or TALOS_REALTIME=0 says otherwise (REQ-RT-08). Refusal mode serves only a
  // static error page without shared memory or a live registry row.
  if (!bridge.refusal_mode) {
    talos::process::RealtimeOutcome realtime{
        .tier = talos::process::LoopTier::kObserver};
    if (talos::process::RealtimeRequested(options.simulation)) {
      realtime = talos::process::ConfigureRealtime({.tier = realtime.tier});
    }
    if (bridge.registration) {
      bridge.registration->set_realtime(realtime);
      bridge.report_registration();
    }
  }
  std::cout << "listening "
            << us_socket_local_port(
                   0, reinterpret_cast<us_socket_t*>(bridge.listener))
            << '\n'
            << std::flush;

  // The loop sleeps until a socket event, a publication on the topic (the
  // wake channel's descriptor) or the timer, which is set before each wait
  // to the bridge's next duty (Bridge::next_wake_ns). Every return from the
  // wait ends in the post handler below, which makes the bridge's pass.
  struct DeadlineTimerExt {
    Bridge* bridge;
    studio::DeadlineTimer* deadline;
  };
  studio::DeadlineTimer deadline_timer;
  auto* loop = reinterpret_cast<us_loop_t*>(uWS::Loop::get());
  auto* timer = us_create_timer(loop, 0, sizeof(DeadlineTimerExt));
  if (!timer) throw std::runtime_error("deadline timer allocation failed");
  *static_cast<DeadlineTimerExt*>(us_timer_ext(timer)) = {&bridge,
                                                          &deadline_timer};
  const auto on_deadline = [](us_timer_t* t) {
    auto* ext = static_cast<DeadlineTimerExt*>(us_timer_ext(t));
    ++ext->bridge->deadline_wakes;
    ext->deadline->OnFired();
  };
  us_poll_t* wake_poll = nullptr;
  if (bridge.wake) {
    wake_poll = WatchReadable(
        loop, bridge.wake->fd(), &bridge, [](us_internal_callback_t* callback) {
          ++WatchedUser<Bridge>(callback)->publication_wakes;
        });
  }
  // The stop pipe: readable from the moment a stop is requested, so a signal
  // landing after the pass's check and before the wait still ends the wait.
  // Level-triggered: the pass that sees the stop removes it.
  us_poll_t* stop_poll = nullptr;
  if (const int stop_fd = talos::process::StopFd(); stop_fd >= 0) {
    stop_poll =
        WatchReadable(loop, stop_fd, &bridge, [](us_internal_callback_t*) {});
  }
  bool stopping = false;
  const auto pass = [&] {
    if (stopping) return;
    ++bridge.wakes;
    if (talos::process::stop_requested.load()) {
      // The loop runs while any socket or poll is open, so the stop closes
      // every one at once, waiting on no peer: the listener, each WebSocket
      // (no close handshake) and each plain HTTP connection, idle, silent
      // or mid-request, which uWS would otherwise hold until its 10 s HTTP
      // idle timeout. A response cut short this way stays visibly
      // incomplete: every one carries its Content-Length and every
      // WebSocket message its frame length.
      stopping = true;
      app.close();
      bridge.assets.Stop();
      bridge.disabled_writes.StopWorker();
      us_timer_close(timer);
      for (us_poll_t* poll : {wake_poll, stop_poll}) {
        if (poll == nullptr) continue;
        us_poll_stop(poll, loop);
        us_poll_free(poll, loop);
      }
      // This pass runs after the loop frees the sockets closed in this
      // iteration, so the ones just closed are freed only by the next one,
      // and the loop leaves only once they are. Without this wake that next
      // iteration waited for uWebSockets' one-second date timer.
      us_wakeup_loop(loop);
      return;
    }
    bridge.service(talos::introspect::monotonic_now_ns());
    const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
    const std::int64_t next_ns = bridge.next_wake_ns(now_ns);
    // Set again only when it would fire too late, or has fired: one that
    // fires early costs a pass that finds nothing due.
    if (const auto ms = deadline_timer.ArmMs(now_ns, next_ns)) {
      us_timer_set(timer, on_deadline, *ms, 0);
    }
  };
  pass();
  // A stop makes the stop pipe readable, which ends the wait in this handler.
  uWS::Loop::get()->addPostHandler(&bridge, [&pass](uWS::Loop*) { pass(); });
  // Normal process termination is handled below; signal exit avoids freeing a
  // running loop.
  app.run();
  uWS::Loop::get()->removePostHandler(&bridge);
  std::cerr << "forwarded=" << bridge.forwarded << " invalid=" << bridge.invalid
            << " lapped=" << bridge.lapped << " held=" << bridge.held
            << " ws_drops=" << bridge.ws_drops << " refused=" << bridge.refused
            << " evicted=" << bridge.evicted
            << " egress_bytes=" << bridge.egress_bytes
            << " wakes=" << bridge.wakes
            << " publication_wakes=" << bridge.publication_wakes
            << " deadline_wakes=" << bridge.deadline_wakes << '\n';
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
