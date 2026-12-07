#include <App.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "drive.h"
#include "origin.h"
#include "pieces.h"
#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "static_files.h"
#include "system.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/process.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/wire.h"
#include "telemetry.h"
// uSockets' callback poll (`us_internal_callback_t`, POLL_TYPE_CALLBACK): how
// its own timers and UDP sockets put a descriptor in the loop. Its public API
// has no other way to watch a descriptor it did not open.
extern "C" {
#include "internal/internal.h"
}
namespace fs = std::filesystem;
namespace {
using studio::EgressBudget;
using studio::kLiveCacheControl;
using studio::LinkedOut;
struct Client {
  // A programmer client's own bucket. A drive client is charged to its
  // slot's (studio::DriveSlots::Budget), which outlives the connection.
  EgressBudget budget;
  // A driver dashboard client (/drive), sent drive_feed; otherwise a
  // programmer client (/telemetry), sent feeds.
  bool drive = false;
  // What this client has been sent of the graph and the telemetry; its
  // updates carry only what changed.
  studio::ClientFeeds feeds;
  studio::DriveFeed drive_feed;
  // What this programmer client has been sent of the game pieces; a drive
  // client, which is sent none, holds none.
  std::unique_ptr<studio::PiecesFeed> pieces;
};
// The manifest is read synchronously on the loop thread that also polls RTMS,
// so it is capped at Studio's own MAX_MANIFEST_BYTES
// (studio/src/data/manifest.ts), which rejects anything larger anyway.
constexpr std::uintmax_t kMaxManifestBytes = std::uintmax_t{1024} * 1024;
// Static 3D simulation scene JSON cap (REQ-DEV-56): 256 KiB.
constexpr std::uintmax_t kMaxSimSceneBytes = std::uintmax_t{256} * 1024;

enum class BoundedReadStatus { kOk, kNotFound, kTooLarge };

struct ScopedFd {
  int fd{-1};
  explicit ScopedFd(int descriptor) : fd(descriptor) {}
  ~ScopedFd() {
    if (fd >= 0) ::close(fd);
  }
  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;
};

// On macOS/BSD, uSockets sets SO_REUSEADDR on explicit ports (port != 0),
// which lets a wildcard `[::]:port` bind succeed alongside an active
// `127.0.0.1:port` or `[::1]:port` listener; the kernel then routes loopback
// traffic to the specific listener instead of the bridge (REQ-OPS-34).
// Probing each loopback address with SO_REUSEADDR and without SO_REUSEPORT
// still allows TIME_WAIT reuse while failing EADDRINUSE against any active
// listener on that address.
bool LoopbackPortHeld(int port) {
  if (port <= 0 || port > 65535) return false;
  const auto probe = [](int family, const sockaddr* address, socklen_t length) {
    const ScopedFd fd{::socket(family, SOCK_STREAM, 0)};
    if (fd.fd < 0) return false;
    if (family == AF_INET6) {
      const int v6only = 1;
      ::setsockopt(fd.fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof v6only);
    }
    const int reuse = 1;
    ::setsockopt(fd.fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse);
    return ::bind(fd.fd, address, length) != 0 && errno == EADDRINUSE;
  };
  sockaddr_in v4{};
  v4.sin_family = AF_INET;
  v4.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  v4.sin_port = htons(static_cast<std::uint16_t>(port));
  if (probe(AF_INET, reinterpret_cast<const sockaddr*>(&v4), sizeof v4)) {
    return true;
  }
  sockaddr_in6 v6{};
  v6.sin6_family = AF_INET6;
  v6.sin6_addr = in6addr_loopback;
  v6.sin6_port = htons(static_cast<std::uint16_t>(port));
  return probe(AF_INET6, reinterpret_cast<const sockaddr*>(&v6), sizeof v6);
}

int OpenShmReadOnly(const std::string& segment) {
  int fd = -1;
  do {
    fd = ::shm_open(segment.c_str(), O_RDONLY, 0);
  } while (fd < 0 && errno == EINTR);
  return fd;
}

// Reads one regular file up to `max_bytes` using O_NONBLOCK + fstat + bounded
// chunked reads so FIFOs, device nodes, and growing files cannot block the
// loop thread or allocate unbounded memory.
BoundedReadStatus ReadBoundedFile(const fs::path& path,
                                  std::uintmax_t max_bytes, std::string& out) {
  out.clear();
  if (path.empty()) return BoundedReadStatus::kNotFound;
  int raw_fd = -1;
  do {
    raw_fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  } while (raw_fd < 0 && errno == EINTR);
  const ScopedFd opened{raw_fd};
  if (opened.fd < 0) return BoundedReadStatus::kNotFound;
  struct stat sb {};
  if (::fstat(opened.fd, &sb) != 0 || !S_ISREG(sb.st_mode) || sb.st_size < 0) {
    return BoundedReadStatus::kNotFound;
  }
  if (static_cast<std::uintmax_t>(sb.st_size) > max_bytes) {
    return BoundedReadStatus::kTooLarge;
  }
  out.reserve(static_cast<std::size_t>(sb.st_size));
  std::array<char, 8192> chunk{};
  for (;;) {
    const ssize_t got = ::read(opened.fd, chunk.data(), chunk.size());
    if (got == 0) break;
    if (got < 0) {
      if (errno == EINTR) continue;
      out.clear();
      return BoundedReadStatus::kNotFound;
    }
    const auto got_size = static_cast<std::size_t>(got);
    if (static_cast<std::uintmax_t>(got_size) > max_bytes - out.size()) {
      out.clear();
      return BoundedReadStatus::kTooLarge;
    }
    out.append(chunk.data(), got_size);
  }
  return BoundedReadStatus::kOk;
}

// The manifest's bytes, or "" when it is absent, unreadable or over the cap.
std::string ReadManifest(const std::string& path) {
  std::string out;
  if (ReadBoundedFile(path, kMaxManifestBytes, out) != BoundedReadStatus::kOk) {
    return {};
  }
  return out;
}
// The id of the segment the shared-memory name `segment` holds now, or
// nullopt while there is none or its creator has not finished initializing
// it. Maps only the header, read-only, and keeps nothing open.
std::optional<std::uint64_t> SegmentId(const std::string& segment) {
  const ScopedFd opened{OpenShmReadOnly(segment)};
  if (opened.fd < 0) return std::nullopt;
  std::optional<std::uint64_t> id;
  struct stat status {};
  // A segment still being sized is shorter than its header; mapping past
  // its end would fault on the first read.
  if (::fstat(opened.fd, &status) == 0 &&
      status.st_size >= static_cast<off_t>(sizeof(RTMSHeader))) {
    void* mapped = ::mmap(nullptr, sizeof(RTMSHeader), PROT_READ, MAP_SHARED,
                          opened.fd, 0);
    if (mapped != MAP_FAILED) {
      const auto* header = static_cast<const RTMSHeader*>(mapped);
      if (header->magic.load(std::memory_order_acquire) == kRtmsMagic) {
        id = header->segment_id;
      }
      ::munmap(mapped, sizeof(RTMSHeader));
    }
  }
  return id;
}
using Socket = uWS::WebSocket<false, true, Client>;

// The MuJoCo gateway's game pieces (README.md "Game pieces"): an optional
// observer read of /sim/telemetry/pieces, latest only. A session without the
// MuJoCo gateway has no writer, and the topic's segment, when the launcher
// created one, stays empty.
struct PiecesTopic {
  static constexpr std::uint32_t kFlags =
      talos::introspect::naming::kSourceFlagOptional |
      talos::introspect::naming::kSourceFlagObserver;
  std::string segment = ShmObjectName(::sim::topics::kPieces);
  std::optional<RTMSQueue> queue;
  std::size_t reader = 0;
  std::uint64_t segment_id = 0;
  std::string attach_error;
  // read_next() copies each message here first.
  std::vector<std::byte> frame =
      std::vector<std::byte>(sizeof(::sim::GamePieces));
  studio::PiecesState state;
  // Messages taken, and messages refused (torn reads, or a message
  // IngestPieces would not draw).
  std::uint64_t events = 0, dropped = 0;

  PiecesTopic() = default;
  PiecesTopic(const PiecesTopic&) = delete;
  PiecesTopic& operator=(const PiecesTopic&) = delete;
  ~PiecesTopic() { detach(); }
  void detach() {
    if (!queue) return;
    queue->release_reader(reader);
    queue.reset();
  }

  // As Bridge::attach, for this topic's layout: its ring is
  // hardware::sim::kPiecesSlots, as the gateway declares it.
  void attach(std::uint64_t id,
              const std::optional<talos::WakeReceiver>& wake) {
    try {
      RTMSQueue next(::sim::topics::kPieces, sizeof(::sim::GamePieces),
                     alignof(::sim::GamePieces),
                     talos::schema::Of<::sim::GamePieces>(),
                     talos::hardware::sim::kPiecesSlots,
                     {OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST});
      if (SegmentId(segment) != id) return;
      const auto claimed = next.register_reader();
      if (!claimed) throw std::runtime_error("RTMS reader slots exhausted");
      detach();
      queue.emplace(std::move(next));
      reader = *claimed;
      if (wake) queue->set_reader_wake(reader, wake->id());
      segment_id = id;
      attach_error.clear();
    } catch (const std::exception& e) {
      if (attach_error != e.what()) {
        attach_error = e.what();
        std::cerr << "cannot attach to " << ::sim::topics::kPieces << " ("
                  << e.what() << "); retrying\n";
      }
    }
  }

  void check(const std::optional<talos::WakeReceiver>& wake) {
    const auto id = SegmentId(segment);
    if (!id || (queue && *id == segment_id)) return;
    attach(*id, wake);
  }

  // Takes the newest message, if one arrived since the last read.
  void read() {
    if (!queue) return;
    for (int attempt = 0; attempt < 4; ++attempt) {
      MessageInfo info;
      const auto result = queue->read_next(reader, frame, info);
      if (result == ReadResult::TORN) {
        ++dropped;
        continue;
      }
      if (result != ReadResult::OK) return;
      ::sim::GamePieces message;
      std::memcpy(&message, frame.data(), sizeof(message));
      if (studio::IngestPieces(state, message)) {
        ++events;
      } else {
        ++dropped;
      }
    }
  }
};

struct Bridge {
  std::string topic;
  // The telemetry topic, once its publisher's segment exists. The bridge
  // serves HTTP and the system graph without it, waits for the segment
  // rather than refusing to start, and re-attaches when the name comes to
  // hold a different segment (a new launcher session, or one created after
  // the last holder of the old one closed it).
  std::string segment;
  std::optional<RTMSQueue> queue;
  std::size_t reader = 0;
  std::uint64_t segment_id = 0;
  bool announced_wait = false;
  // The wake channel (talOS/rtms README "Wake channel"): the reader slot
  // names this receiver, so a publication wakes the loop. Empty when none
  // could be made; the loop then reads every WakeSchedule::kFallbackNs.
  std::optional<talos::WakeReceiver> wake;
  // The last read stopped at its page budget, or could not arm the wake:
  // there may be pages to read, so the loop comes back in kFallbackNs.
  bool backlog = false;
  // Every duty the loop wakes for on its own (next_wake_ns).
  studio::WakeSchedule schedule;
  // The game pieces, read beside the telemetry and woken by the same
  // receiver; not read in refusal mode.
  PiecesTopic pieces;
  std::string attach_error;
  // Every send to a client leaves in one of its passes (pass_clients).
  studio::ClientRotation<Socket*> clients;
  // Reserves the shared programmer bucket for a client waiting past
  // kSharedReserveDelayNs for a large message (studio::SharedReservation).
  studio::SharedReservation<Socket*> shared_reservation;
  us_listen_socket_t* listener = nullptr;
  // ws_drops counts messages the socket refused; that client is then
  // resynchronized (the whole graph, a telemetry keyframe). A graph or
  // telemetry update the budget defers is not counted: the client's next
  // update carries its changes. forwarded counts complete producer ticks.
  std::uint64_t invalid = 0, ws_drops = 0, forwarded = 0;
  // Frames the publisher overwrote before this bridge read them: it never
  // waits for the bridge, so a stalled bridge is lapped instead.
  std::uint64_t lapped = 0;
  // Client passes held because the client still had output buffered: a
  // client that stopped reading costs the others no turn and no budget.
  std::uint64_t held = 0;
  // read_next() copies each page here and validates the copy before
  // ingesting commits side effects (client sends, counters).
  std::vector<std::byte> frame =
      std::vector<std::byte>(talos::telemetry_wire::slot_bytes);
  std::size_t max_clients = 4;
  std::uint64_t refused = 0, egress_bytes = 0;
  // The shared bucket and every client's rate, with the drive clients'
  // budget reserved out of the total (studio::BridgeEgress).
  studio::BridgeEgress egress;
  // The driver dashboard, when [studio] dashboard names a layout that
  // parses (studio/bridge/drive.h): /drive/layout.json, the drive clients'
  // mask and slots, and the summary built from the launcher's manifest,
  // the registry and, for what the manifest does not say (`critical`, or
  // the roster when there is no manifest), the config. Drive clients that
  // took a newer one's slot are counted in evicted.
  std::optional<talos::telemetry::DashboardLayout> layout;
  std::string layout_json;
  studio::DriveMask drive_mask;
  studio::DriveSlots<Socket*> drive_clients;
  std::vector<studio::DriveRosterEntry> config_roster;
  std::string manifest_path;
  std::vector<talos::introspect::NodeSnapshot> registry_nodes;
  bool registry_read = false;  // the last refresh could open the registry
  bool refusal_mode = false;   // --refusal-file: serving a phase-1 refusal
  bool simulation = false;     // --sim: timeshare unless TALOS_REALTIME=1
  std::string drive_summary;
  std::uint64_t evicted = 0;
  // Returns from the event loop's wait (every one, whatever woke it), and of
  // them the ones a telemetry publication or a deadline timer woke.
  std::uint64_t wakes = 0, publication_wakes = 0, deadline_wakes = 0;
  // Live registry claim (claimed only when --session-id is nonzero, as the
  // launcher passes; standalone runs leave the registry untouched) and the
  // monotonic pass counter published as dispatch_count so the launcher's
  // liveness check detects a hung bridge (REQ-OPS-30).
  std::uint64_t session_id = 0;
  std::uint64_t loop_passes = 0;
  std::optional<talos::introspect::NodeRegistration> registration;

  void report_registration() {
    if (!registration) return;
    registration->begin_sample();
    registration->heartbeat();
    registration->set_dispatch_count(loop_passes);
    registration->set_source(0, forwarded,
                             lapped + telemetry_state.incomplete_ticks,
                             queue ? queue->writer_sequence() : 0, 0, 0, 0);
    registration->set_source(1, pieces.events, pieces.dropped,
                             pieces.queue ? pieces.queue->writer_sequence() : 0,
                             0, 0, 0);
    registration->end_sample();
  }

  Bridge() = default;
  Bridge(const Bridge&) = delete;
  Bridge& operator=(const Bridge&) = delete;
  ~Bridge() { detach(); }

  void detach() {
    if (!queue) return;
    queue->release_reader(reader);
    queue.reset();
  }

  // Attaches to segment `id` of the topic. False, logged once per distinct
  // error, when the segment cannot be used yet; the next check retries.
  bool attach(std::uint64_t id) {
    try {
      // A reader's policy only decides whether it may take the slot the
      // writer is about to reuse; overwrite is right for any publisher.
      RTMSQueue next(topic, talos::telemetry_wire::slot_bytes, 8,
                     talos::schema::Bytes(), talos::telemetry_wire::slot_count,
                     {OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE});
      // Replaced while attaching: which one `next` mapped is unknown.
      if (SegmentId(segment) != id) return false;
      const auto claimed = next.register_reader();
      if (!claimed) throw std::runtime_error("RTMS reader slots exhausted");
      detach();
      queue.emplace(std::move(next));
      reader = *claimed;
      if (wake) queue->set_reader_wake(reader, wake->id());
      segment_id = id;
      attach_error.clear();
      std::cerr << "attached to " << topic << '\n';
      return true;
    } catch (const std::exception& e) {
      if (attach_error != e.what()) {
        attach_error = e.what();
        std::cerr << "cannot attach to " << topic << " (" << e.what()
                  << "); retrying\n";
      }
      return false;
    }
  }

  // Attaches when the segment appears, re-attaches when the name holds a
  // different one. A segment whose name was unlinked is kept: nothing
  // replaces it until a new one appears.
  void check_segment() {
    const auto id = SegmentId(segment);
    if (!id) {
      if (!queue && !announced_wait) {
        announced_wait = true;
        std::cerr << "waiting for " << topic << " (start its publisher)\n";
      }
      return;
    }
    if (queue && *id == segment_id) return;
    if (queue) std::cerr << topic << " was replaced; re-attaching\n";
    attach(*id);
  }

  // Checks every 100 ms while waiting, every second once attached (a
  // replacement is rare; each check is a few syscalls).
  static constexpr std::int64_t kWaitingCheckNs = 100'000'000;
  static constexpr std::int64_t kAttachedCheckNs = 1'000'000'000;
  void watch(std::int64_t now_ns) {
    if (now_ns < schedule.check_due_ns) return;
    check_segment();
    pieces.check(wake);
    schedule.check_due_ns =
        now_ns + (queue ? kAttachedCheckNs : kWaitingCheckNs);
  }

  // Each programmer client's own refill rate, B/s.
  double client_rate() const {
    return egress.plan().programmer_client_bytes_per_s;
  }

  // Whether `framed_bytes` fit the client's bucket and, for a programmer
  // client, the shared bucket now, and the client has nothing buffered.
  // Spends nothing. A send the budget defers is due again when its buckets
  // will hold it (schedule); one deferred for buffered output is retried by
  // the socket's drain handler.
  // `now` is the pass's instant, not each client's: every client in a pass
  // sees the buckets at one level, so a refill landing between two clients
  // cannot hand the turn of one that could not yet afford a message to a
  // later one with a message of the same size.
  // `own_room`: what a programmer client's own bucket must hold beyond the
  // bytes (studio::AffordProgrammerSend).
  bool affordable(
      Socket* client, std::size_t framed_bytes, std::int64_t now,
      studio::ClientFeeds::Feed feed = studio::ClientFeeds::Feed::kGraph,
      std::size_t own_room = 0) {
    Client* data = client->getUserData();
    EgressBudget* budget = budget_of(client);
    // An evicted drive client holds no slot and is sent nothing more.
    if (budget == nullptr) return false;
    if (data->drive) {
      std::int64_t wait_ns = 0;
      if (!egress.Affordable(*budget, true, framed_bytes, now, wait_ns)) {
        schedule.Deferred(now, wait_ns);
        return false;
      }
      if (client->getBufferedAmount() != 0) {
        ++held;
        return false;
      }
      return true;
    }
    return studio::AffordProgrammerSend(
        shared_reservation, egress, schedule, client, *budget, framed_bytes,
        own_room, feed, now, client->getBufferedAmount() != 0, held);
  }

  // The bucket a client's sends are charged to: a programmer client's own,
  // a drive client's slot's; nullptr for a drive client holding no slot.
  EgressBudget* budget_of(Socket* client) {
    Client* data = client->getUserData();
    return data->drive ? drive_clients.Budget(client) : &data->budget;
  }

  // Sends one message the caller found affordable and charges it.
  bool send_now(Socket* client, std::string_view bytes, uWS::OpCode opcode) {
    EgressBudget* budget = budget_of(client);
    if (budget == nullptr) return false;
    if (client->send(bytes, opcode) == Socket::DROPPED) {
      ++ws_drops;
      return false;
    }
    const auto size = EgressBudget::framed(bytes.size());
    const bool is_drive = client->getUserData()->drive;
    egress.Spend(*budget, is_drive, size);
    if (!is_drive) shared_reservation.OnSend(client);
    egress_bytes += size;
    return true;
  }

  // Brings one client toward the latest graph and tick: each whole on join,
  // then change-only updates, the graph first (studio::ClientFeeds).
  // Returns whether it sent the client anything. Only a pass calls it, with
  // the pass's instant.
  bool pump(Socket* client, std::int64_t now_ns) {
    // Every successful send is charged to egress_bytes (send_now).
    const std::uint64_t charged = egress_bytes;
    Client* data = client->getUserData();
    if (data->drive) {
      data->drive_feed.Pump(
          drive_summary, telemetry_state, drive_mask.For(telemetry_state),
          now_ns,
          [this, client, now_ns](std::size_t framed_bytes) {
            return affordable(client, framed_bytes, now_ns);
          },
          [this, client](std::string_view text) {
            return send_now(client, text, uWS::OpCode::TEXT);
          },
          [this, client](std::string_view page) {
            return send_now(client, page, uWS::OpCode::BINARY);
          });
      return egress_bytes != charged;
    }
    // Room the client's telemetry updates leave for an owed pieces message
    // (studio::PiecesRoom).
    const std::size_t pieces_room =
        data->pieces ? studio::PiecesRoom(data->feeds, telemetry_state,
                                          *data->pieces, pieces.state)
                     : 0;
    data->feeds.Pump(
        system_graph, telemetry_state, now_ns, client_rate(),
        [this, client, now_ns](std::size_t framed_bytes,
                               studio::ClientFeeds::Feed feed,
                               std::size_t own_room) {
          return affordable(client, framed_bytes, now_ns, feed, own_room);
        },
        [this, client](std::string_view text) {
          return send_now(client, text, uWS::OpCode::TEXT);
        },
        [this, client](std::string_view page) {
          return send_now(client, page, uWS::OpCode::BINARY);
        },
        shared_reservation.PreferTelemetry(client), pieces_room);
    // The game pieces, from their allowance (studio::PumpPieces).
    if (!data->pieces) return egress_bytes != charged;
    studio::PumpPieces(
        data->feeds, telemetry_state, *data->pieces, pieces.state, now_ns,
        client_rate(),
        [this, client, now_ns](std::size_t framed_bytes) {
          return affordable(client, framed_bytes, now_ns,
                            studio::ClientFeeds::Feed::kPieces);
        },
        [this, client](std::string_view message) {
          return send_now(client, message, uWS::OpCode::BINARY);
        });
    // A message waiting on its allowance is due when the allowance covers it.
    schedule.Deferred(now_ns, data->pieces->wait_ns());
    return egress_bytes != charged;
  }

  // Offers every client what is due: each drive client, whose own bucket
  // nobody else spends, then the programmer clients in rotation with shared
  // bucket reservation (studio::ClientRotation, studio::SharedReservation).
  void pass_clients() {
    const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
    for (Socket* client : drive_clients.clients()) pump(client, now_ns);
    shared_reservation.Pass(clients, now_ns, [this, now_ns](Socket* client) {
      return pump(client, now_ns);
    });
  }

  // A client's output drained: a drive client is offered what is due at
  // once; a programmer client gets a pass, which offers it its turn behind
  // any reserved or earlier client.
  void drained(Socket* client) {
    const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
    if (client->getUserData()->drive) {
      pump(client, now_ns);
      return;
    }
    shared_reservation.Pass(clients, now_ns, [this, now_ns](Socket* offered) {
      return pump(offered, now_ns);
    });
  }

  // The drive summary from the manifest as it is now, the latest registry
  // rows and the config's roster (studio::BuildDriveSummary). Built only while
  // a drive client is connected, so the manifest is not read for nobody.
  void refresh_drive_summary() {
    drive_summary = studio::DriveSummaryJson(studio::BuildDriveSummary(
        config_roster, registry_read ? &registry_nodes : nullptr,
        ReadManifest(manifest_path)));
  }

  // The decoded feed: latest dictionary and latest complete tick, backing
  // /telemetry.json, /channels.json and every client's updates.
  studio::TelemetryState telemetry_state;

  struct RegistryIdentity {
    dev_t dev{0};
    ino_t ino{0};
    bool valid() const { return dev != 0 || ino != 0; }
    bool operator==(const RegistryIdentity&) const = default;
  };

  // Opened lazily: the bridge may well start before any node, and a viewer
  // that refuses to run until the robot is up is a viewer you cannot use to
  // watch the robot come up. Re-checked on each refresh so a standalone
  // bridge drops an unlinked segment and attaches cleanly to any replacement.
  std::string registry_segment =
      ShmObjectName(talos::introspect::kRegistryPath);
  std::optional<talos::introspect::RegistryReader> registry;
  std::optional<RegistryIdentity> registry_identity;
  // The latest refresh; empty until the first, so no client is sent "{}".
  studio::SystemGraphDocument system_graph;
  bool system_json_oversized = false;
  std::int64_t started_wall_ns = talos::introspect::wall_now_ns();

  void sync_registry() {
    const ScopedFd before{OpenShmReadOnly(registry_segment)};
    if (before.fd < 0) {
      registry.reset();
      registry_identity.reset();
      return;
    }
    struct stat before_stat {};
    if (::fstat(before.fd, &before_stat) != 0) {
      registry.reset();
      registry_identity.reset();
      return;
    }
    const RegistryIdentity current{before_stat.st_dev, before_stat.st_ino};
    // On Linux (/dev/shm tmpfs), (st_dev, st_ino) uniquely identifies the live
    // segment while our existing mapping pins its inode, so a match proves the
    // path still points to the same segment with no remap. On macOS, fstat on a
    // POSIX shm descriptor reports dev/ino 0, so reopen on refresh to pick up
    // any unlink or replacement.
    if (registry && current.valid() && registry_identity &&
        *registry_identity == current) {
      return;
    }

    // Reopen while `before.fd` pins the observed inode so an unlink+recreate
    // cannot recycle (st_dev, st_ino) underneath RegistryReader::open().
    registry.reset();
    registry_identity.reset();
    auto opened = talos::introspect::RegistryReader::open();
    if (!opened) return;
    registry = std::move(opened);

    if (!current.valid()) return;
    const ScopedFd after{OpenShmReadOnly(registry_segment)};
    struct stat after_stat {};
    if (after.fd >= 0 && ::fstat(after.fd, &after_stat) == 0 &&
        RegistryIdentity{after_stat.st_dev, after_stat.st_ino} == current) {
      registry_identity = current;
    }
  }

  void refresh_system() {
    sync_registry();

    studio::SystemGraphInput input;
    input.bridge = {.topic = topic,
                    .clients = clients.clients().size(),
                    .frames_forwarded = forwarded,
                    .invalid = invalid,
                    .ws_drops = ws_drops,
                    .refused = refused,
                    .egress_bytes = egress_bytes};
    input.wall_ns = talos::introspect::wall_now_ns();
    input.monotonic_ns = talos::introspect::monotonic_now_ns();
    if (registry) {
      input.registry_available = true;
      input.node_capacity = registry->node_capacity();
      input.source_capacity = registry->source_capacity();
      input.nodes = registry->nodes();
    }
    registry_nodes = input.nodes;
    registry_read = input.registry_available;
    if (layout && !drive_clients.clients().empty()) refresh_drive_summary();

    // The bridge is a participant, not a neutral observer: it holds a reader
    // slot on the telemetry topic. Replace its own live registry row with
    // self(), which carries exact forwarded/lapped/sequence counters and keeps
    // studio_bridge visible even when the registry is unavailable, without
    // duplicating studio_bridge in /system.json.
    const auto own_pid = static_cast<std::uint64_t>(::getpid());
    std::erase_if(input.nodes,
                  [own_pid](const talos::introspect::NodeSnapshot& node) {
                    return node.pid == own_pid &&
                           node.name == studio::kStudioBridgeNodeName;
                  });
    input.nodes.push_back(self());

    system_graph = studio::BuildSystemGraph(input);

    // A send must fit the egress burst, so a larger graph is never delivered
    // whole: a client that needs it gets nothing, and Studio marks its last
    // graph stale. Logged once per crossing, not on every refresh.
    const bool oversized =
        static_cast<double>(EgressBudget::framed(system_graph.json.size())) >
        EgressBudget::kBurstBytes;
    if (oversized && !system_json_oversized) {
      std::cerr << "system graph is " << system_graph.json.size()
                << " B, over the " << EgressBudget::kBurstBytes
                << " B WebSocket egress burst; clients will not receive it "
                   "(/system.json still serves it)\n";
    }
    system_json_oversized = oversized;
    // Clients are sent it by pump(), as text on the WebSocket, so a client
    // tells the two message families apart by frame type.
  }

  // This process as /system.json reports it, carrying exact bridge counters.
  talos::introspect::NodeSnapshot self() const {
    talos::introspect::NodeSnapshot node;
    node.name = studio::kStudioBridgeNodeName;
    node.target = "//studio/bridge:studio_bridge";
    node.pid = static_cast<std::uint64_t>(::getpid());
    node.session_id = session_id;
    node.flags = simulation ? talos::introspect::kFlagSimulation : 0u;
    node.start_wall_ns = started_wall_ns;
    node.heartbeat_monotonic_ns = talos::introspect::monotonic_now_ns();
    node.alive = true;
    node.dispatch_count = forwarded;
    node.declared_source_count = 2;

    talos::introspect::SourceSnapshot source;
    // A watcher, not a fetcher: the reader is registered with
    // ReadMode::SEQUENCE, so it sees every page in order rather than only the
    // newest, unless the publisher laps it. Lapped pages and the ticks they
    // left incomplete count as dropped; a deferred client update loses
    // nothing, so it does not.
    source.kind = talos::event::SourceKind::WATCHER;
    source.name = topic;
    source.message_bytes =
        static_cast<std::uint32_t>(talos::telemetry_wire::slot_bytes);
    source.events = forwarded;
    source.dropped = lapped + telemetry_state.incomplete_ticks;
    source.sequence = queue ? queue->writer_sequence() : 0;
    node.sources.push_back(std::move(source));

    // The game pieces: a fetcher of the newest message, read only to show.
    talos::introspect::SourceSnapshot read_pieces;
    read_pieces.id = 1;
    read_pieces.kind = talos::event::SourceKind::FETCHER;
    read_pieces.name = ::sim::topics::kPieces;
    read_pieces.message_bytes =
        static_cast<std::uint32_t>(sizeof(::sim::GamePieces));
    read_pieces.alignment =
        static_cast<std::uint32_t>(alignof(::sim::GamePieces));
    read_pieces.flags = PiecesTopic::kFlags;
    read_pieces.events = pieces.events;
    read_pieces.dropped = pieces.dropped;
    read_pieces.sequence = pieces.queue ? pieces.queue->writer_sequence() : 0;
    node.sources.push_back(std::move(read_pieces));
    return node;
  }

  // Reads what the topic holds, up to a page budget (`backlog` when it stops
  // there).
  void read_queue() {
    backlog = false;
    if (!queue) return;
    // Bound work so HTTP and client socket processing cannot starve.
    for (unsigned count = 0;; ++count) {
      if (count == 256) {
        backlog = true;
        break;
      }
      MessageInfo info;
      const auto result = queue->read_next(reader, frame, info);
      if (result == ReadResult::TORN) {
        ++invalid;
        continue;
      }
      if (result != ReadResult::OK) break;
      lapped += info.dropped;
      auto bytes = talos::telemetry_wire::payload(frame);
      if (bytes.empty()) {
        ++invalid;
        continue;
      }
      const bool had_frame = telemetry_state.has_frame;
      const std::uint64_t sequence = telemetry_state.sequence_id;
      if (!studio::IngestTelemetry(telemetry_state, bytes,
                                   talos::introspect::monotonic_now_ns())) {
        ++invalid;
        continue;
      }
      if (telemetry_state.has_frame &&
          (!had_frame || telemetry_state.sequence_id != sequence)) {
        ++forwarded;
      }
    }
  }

  // One pass of the loop, whatever woke it: the wake channel's protocol
  // (drain, read until empty, arm, and read again while an arm finds a
  // page), the segment check, the graph refresh, and every client's due
  // sends. Arming before pass_clients() writes to client sockets ensures a
  // publication arriving while clients are pumped wakes the next wait rather
  // than racing an unarmed reader. Each client is sent its changed counters
  // at most every GraphFeed::kUpdateNs (or a deferral notice), so Studio
  // keeps measuring node rates from successive graphs' counters and does not
  // mark a merely rate-deferred graph stale unless a shared-bucket
  // reservation pauses notices past Studio's staleness threshold
  // (docs/DATA_FLOW.md).
  void service(std::int64_t now_ns) {
    if (refusal_mode) {
      schedule.BeginPass();
      pass_clients();
      ++loop_passes;
      report_registration();
      return;
    }
    if (wake) wake->drain();
    watch(now_ns);
    schedule.BeginPass();
    // Refreshed before the clients are pumped, so a graph update due with
    // the refresh goes out on this pass, not on the next wake.
    if (schedule.RefreshDue(now_ns)) {
      schedule.refreshed_ns = now_ns;
      refresh_system();
    }
    read_queue();
    if (queue && wake) {
      // Three tries: a slot this queue no longer holds never arms, and must
      // not make the loop spin; it falls back to reading every kFallbackNs.
      for (int attempt = 0; !backlog; ++attempt) {
        if (queue->arm_wake(reader)) break;
        if (attempt == 2) {
          backlog = true;
          break;
        }
        read_queue();
      }
    }
    // The pieces share the receiver: read, arm, and read again while an arm
    // finds a message (three tries, then the fallback cadence).
    pieces.read();
    if (pieces.queue && wake) {
      for (int attempt = 0;; ++attempt) {
        if (pieces.queue->arm_wake(pieces.reader)) break;
        if (attempt == 2) {
          backlog = true;
          break;
        }
        pieces.read();
      }
    }
    // Every pass, not only on a new tick: a pass woken by the budget's refill
    // or a client's heartbeat (next_wake_ns) sends what is due.
    pass_clients();
    ++loop_passes;
    report_registration();
  }

  // When the loop must next run with no socket event or publication
  // (studio::WakeSchedule::NextWakeNs).
  std::int64_t next_wake_ns(std::int64_t now_ns) const {
    if (refusal_mode) {
      std::int64_t due = now_ns + 1'000'000'000;
      const auto consider = [&due, now_ns](std::int64_t candidate_ns) {
        if (candidate_ns > now_ns && candidate_ns < due) due = candidate_ns;
      };
      if (schedule.retry_ns != studio::kNeverNs) {
        due =
            std::min(due, std::max(schedule.retry_ns,
                                   now_ns + studio::WakeSchedule::kFallbackNs));
      }
      for (Socket* client : drive_clients.clients()) {
        consider(client->getUserData()->drive_feed.NextDueNs());
      }
      return std::max(due, now_ns + 1);
    }
    std::int64_t due = schedule.NextWakeNs(
        now_ns, !wake || backlog, system_graph, [this](const auto& visit) {
          visit(shared_reservation);
          for (Socket* client : clients.clients())
            visit(client->getUserData()->feeds);
          for (Socket* client : drive_clients.clients())
            visit(client->getUserData()->drive_feed);
        });
    // If a budget deferral's wait elapsed between pass_clients() and here,
    // WakeSchedule::NextWakeNs skipped retry_ns (<= now_ns); come back at
    // kFallbackNs rather than stalling until the next 250 ms refresh.
    if (schedule.retry_ns != studio::kNeverNs && schedule.retry_ns <= now_ns) {
      due = std::min(due, now_ns + studio::WakeSchedule::kFallbackNs);
    }
    return due;
  }
};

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
  us_poll_init(poll, fd, POLL_TYPE_CALLBACK);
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
// Where to build the pages is known only to whoever made the webroot: a
// robot repository's `studio_webroot` (webroot.bzl) leaves NOT_BUILT.txt
// there naming the talOS checkout its `studio_web` reads, and its first line
// is the command; without one the answer names no directory, since this
// bridge cannot know which checkout (talOS's own, a submodule, a sibling
// `local_path_override`) the reader uses.
std::string NotBuiltCommand(const fs::path& webroot) {
  std::string content;
  constexpr std::size_t kMaxLine = 1024;
  if (ReadBoundedFile(webroot / "NOT_BUILT.txt", kMaxManifestBytes, content) ==
      BoundedReadStatus::kOk) {
    const std::size_t nl = content.find('\n');
    std::string_view line = nl == std::string::npos
                                ? std::string_view{content}
                                : std::string_view{content}.substr(0, nl);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (!line.empty() && line.size() <= kMaxLine) {
      return std::string{line};
    }
  }
  return "build them with `bazel build //studio:web_dist` in the talOS "
         "checkout this workspace uses (talOS itself, or the one a robot "
         "repository's MODULE.bazel `talos` override names)";
}

// What `/` and `/drive` answer, 503, while the webroot holds no such page,
// and what the bridge logs at startup. Two readers see it: a developer whose
// talOS checkout never built the pages, and
// a drive team whose installed bundle lost them. `talos_bundle` places the
// webroot at `<bundle>/studio/webroot` beside `bundle_manifest.toml`, so a
// webroot with that manifest two levels up is served from a bundle and the
// answer leads with installing it again; it names both remedies either way.
// A page that is there but links out of the webroot (LinkedOut) is not
// missing, and the answer says so instead.
std::string MissingPage(const fs::path& webroot, std::string_view page) {
  if (const fs::path out = LinkedOut(webroot, page); !out.empty()) {
    return "Studio's pages are not served: " + (webroot / page).string() +
           " links to " + out.string() +
           ", outside the webroot, and the bridge serves only files inside "
           "the webroot's real tree. Serve a webroot that holds the pages "
           "themselves (`bazel run` and an installed bundle do; a sandboxed "
           "Bazel test's runfiles link each file out).\n";
  }
  std::error_code absent;
  const bool bundle =
      webroot.filename() == "webroot" &&
      webroot.parent_path().filename() == "studio" &&
      fs::is_regular_file(
          webroot.parent_path().parent_path() / "bundle_manifest.toml", absent);
  const std::string where = webroot.string() + " has no " + std::string(page);
  const std::string build =
      NotBuiltCommand(webroot) + ", then start the session again";
  const std::string install =
      "install a bundle built from the current checkout with "
      "`tools/deploy.sh install <bundle>`, then restart the service "
      "(docs/DEPLOYMENT.md)";
  if (bundle) {
    return "Studio's pages are missing from the installed bundle: " + where +
           ".\nOn the robot, " + install + ". In a development checkout, " +
           build + ".\n";
  }
  return "Studio's pages are not built: " + where +
         ".\nIn a development checkout, " + build + ". On a robot, " + install +
         ". studio/README.md, \"Built pages\", says where each workspace "
         "serves them from.\n";
}

// uWebSockets' idle timeout for a client, in seconds. With T - m seconds
// gone without data from the client (or a drain of its backlog) it pings,
// and it closes the client if nothing arrives in the next m: m is 4, 8 or
// 16 s, 8 at T = 16 (WebSocketContextData::calculateIdleTimeoutCompnents).
// uSockets checks timeouts every 4 s, so the ping can go up to 4 s early,
// and a client that stopped answering loses its slot 12 to 16 s after the
// last data it sent. 16 is the smallest T with an 8 s pong window, which
// covers five retransmissions of a lost pong at TCP's 200 ms minimum RTO
// (sent by 6.2 s). The bound and its reason: docs/DATA_FLOW.md "Telemetry,
// Studio, and the radio boundary". uWebSockets refuses T below 8 or above
// 960.
constexpr unsigned kIdleTimeoutS = 16;
constexpr unsigned kMinIdleTimeoutS = 8;
constexpr unsigned kMaxIdleTimeoutS = 960;
}  // namespace
int main(int argc, char** argv) try {
  // `--describe`: answer what this process is without touching shared memory,
  // sockets, or the HTTP port, so the launcher can probe this binary like any
  // other node and carry it in the declared graph. `--config`, `--sim`, and
  // `--session-id` are accepted and otherwise ignored, because the launcher
  // probes every binary with the same flags.
  for (int i = 1; i < argc; ++i) {
    if (std::string_view(argv[i]) != "--describe") continue;
    std::string config_path;
    for (int j = 1; j < argc; ++j) {
      const std::string_view argument = argv[j];
      static constexpr std::string_view kConfig = "--config";
      if (argument == kConfig) {
        if (j + 1 >= argc || std::string_view(argv[j + 1]).empty()) {
          std::cerr << "studio_bridge --describe: --config requires a path\n";
          return 2;
        }
        config_path = argv[++j];
      } else if (argument.starts_with(kConfig) &&
                 argument.size() > kConfig.size() &&
                 argument[kConfig.size()] == '=') {
        const std::string_view value = argument.substr(kConfig.size() + 1);
        if (value.empty()) {
          std::cerr << "studio_bridge --describe: --config requires a path\n";
          return 2;
        }
        config_path = std::string(value);
      }
    }
    // The watched topic is read from [studio] topic in robot configuration.
    std::string topic = "/talos/telemetry";
    if (!config_path.empty()) {
      try {
        const auto robot = talos::config::ParseRobotConfig(config_path);
        topic = robot.studio.topic;
      } catch (const std::exception& e) {
        std::cerr << "studio_bridge --describe: cannot parse " << config_path
                  << " (" << e.what() << "); describing the default topic\n";
      }
    }
    talos::introspect::Description description;
    description.name = "studio_bridge";
    description.target = "//studio/bridge:studio_bridge";
    // Every topic end names its schema and ring layout (the launcher creates
    // the segment from them): the telemetry byte topic's, as its producer
    // declares it and as the queue below attaches.
    talos::introspect::naming::SourceShape source{
        talos::event::SourceKind::WATCHER, topic,
        static_cast<std::uint32_t>(talos::telemetry_wire::slot_bytes), 0};
    const talos::schema::Identity bytes = talos::schema::Bytes();
    source.schema = bytes.name;
    source.schema_hash = bytes.hash;
    source.alignment = 8;
    source.slots =
        static_cast<std::uint32_t>(talos::telemetry_wire::slot_count);
    description.sources.push_back(std::move(source));
    // The game pieces (README.md "Game pieces"): optional, since only the
    // MuJoCo gateway writes them, and an observer's read, on the topic's
    // ring (talOS/hardware/sim_rings.h), as the gateway declares it. After the
    // telemetry watcher, which stays first.
    talos::introspect::naming::SourceShape pieces{
        talos::event::SourceKind::FETCHER, ::sim::topics::kPieces,
        static_cast<std::uint32_t>(sizeof(::sim::GamePieces)),
        PiecesTopic::kFlags};
    const talos::schema::Identity pieces_schema =
        talos::schema::Of<::sim::GamePieces>();
    pieces.schema = pieces_schema.name;
    pieces.schema_hash = pieces_schema.hash;
    pieces.bfbs = pieces_schema.bfbs;
    pieces.alignment = static_cast<std::uint32_t>(alignof(::sim::GamePieces));
    pieces.slots =
        static_cast<std::uint32_t>(talos::hardware::sim::kPiecesSlots);
    description.sources.push_back(std::move(pieces));
    std::cout << talos::introspect::DescribeToJson(description);
    return 0;
  }
  // `--declared` and `--manifest` are lifted out before anything reads a
  // position, so either can be passed anywhere on the line without shifting
  // the positional arguments.
  std::vector<const char*> args;
  args.push_back(argc > 0 ? argv[0] : "studio_bridge");
  std::string declared_path;
  std::string manifest_path;
  std::string sim_scene_path;
  std::string config_path;
  std::string refusal_file;
  std::string refusal_reason;
  std::string listen_host;
  std::uint64_t session_id = 0;
  bool bad_session_id = false;
  bool bad_option = false;
  bool simulation = false;
  unsigned idle_timeout_s = kIdleTimeoutS;
  bool bad_idle_timeout = false;
  const auto parse_nonempty = [&](std::string_view value, std::string& target) {
    if (value.empty()) {
      bad_option = true;
    } else {
      target.assign(value);
    }
  };
  const auto parse_session_id = [&](std::string_view value) {
    std::uint64_t parsed = 0;
    const auto [end, error] =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size()) {
      bad_session_id = true;
    } else {
      session_id = parsed;
    }
  };
  const auto parse_idle_timeout = [&](std::string_view value) {
    unsigned parsed = 0;
    const auto [end, error] =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    if (error != std::errc{} || end != value.data() + value.size() ||
        parsed < kMinIdleTimeoutS || parsed > kMaxIdleTimeoutS) {
      bad_idle_timeout = true;
    } else {
      idle_timeout_s = parsed;
    }
  };
  for (int i = 1; i < argc; ++i) {
    const std::string_view argument = argv[i];
    static constexpr std::string_view kConfig = "--config";
    static constexpr std::string_view kDeclared = "--declared";
    static constexpr std::string_view kManifest = "--manifest";
    static constexpr std::string_view kSimScene = "--sim-scene";
    static constexpr std::string_view kSessionId = "--session-id";
    static constexpr std::string_view kRefusalFile = "--refusal-file";
    static constexpr std::string_view kRefusalReason = "--refusal-reason";
    static constexpr std::string_view kIdleTimeoutS = "--idle-timeout-s";
    static constexpr std::string_view kHost = "--host";
    if (argument == "--sim") {
      simulation = true;
      continue;
    }
    if (argument == kHost && i + 1 < argc) {
      parse_nonempty(argv[++i], listen_host);
      continue;
    }
    if (argument.starts_with(kHost) && argument.size() > kHost.size() &&
        argument[kHost.size()] == '=') {
      parse_nonempty(argument.substr(kHost.size() + 1), listen_host);
      continue;
    }
    if (argument == kConfig && i + 1 < argc) {
      parse_nonempty(argv[++i], config_path);
      continue;
    }
    if (argument.starts_with(kConfig) && argument.size() > kConfig.size() &&
        argument[kConfig.size()] == '=') {
      parse_nonempty(argument.substr(kConfig.size() + 1), config_path);
      continue;
    }
    if (argument == kRefusalFile && i + 1 < argc) {
      parse_nonempty(argv[++i], refusal_file);
      continue;
    }
    if (argument.starts_with(kRefusalFile) &&
        argument.size() > kRefusalFile.size() &&
        argument[kRefusalFile.size()] == '=') {
      parse_nonempty(argument.substr(kRefusalFile.size() + 1), refusal_file);
      continue;
    }
    if (argument == kRefusalReason && i + 1 < argc) {
      parse_nonempty(argv[++i], refusal_reason);
      continue;
    }
    if (argument.starts_with(kRefusalReason) &&
        argument.size() > kRefusalReason.size() &&
        argument[kRefusalReason.size()] == '=') {
      parse_nonempty(argument.substr(kRefusalReason.size() + 1),
                     refusal_reason);
      continue;
    }
    if (argument == kSessionId && i + 1 < argc) {
      parse_session_id(argv[++i]);
      continue;
    }
    if (argument.starts_with(kSessionId) &&
        argument.size() > kSessionId.size() &&
        argument[kSessionId.size()] == '=') {
      parse_session_id(argument.substr(kSessionId.size() + 1));
      continue;
    }
    if (argument == kIdleTimeoutS && i + 1 < argc) {
      parse_idle_timeout(argv[++i]);
      continue;
    }
    if (argument.starts_with(kIdleTimeoutS) &&
        argument.size() > kIdleTimeoutS.size() &&
        argument[kIdleTimeoutS.size()] == '=') {
      parse_idle_timeout(argument.substr(kIdleTimeoutS.size() + 1));
      continue;
    }
    if (argument == kDeclared && i + 1 < argc) {
      parse_nonempty(argv[++i], declared_path);
      continue;
    }
    if (argument.starts_with(kDeclared) && argument.size() > kDeclared.size() &&
        argument[kDeclared.size()] == '=') {
      parse_nonempty(argument.substr(kDeclared.size() + 1), declared_path);
      continue;
    }
    if (argument == kManifest && i + 1 < argc) {
      parse_nonempty(argv[++i], manifest_path);
      continue;
    }
    if (argument.starts_with(kManifest) && argument.size() > kManifest.size() &&
        argument[kManifest.size()] == '=') {
      parse_nonempty(argument.substr(kManifest.size() + 1), manifest_path);
      continue;
    }
    if (argument == kSimScene && i + 1 < argc) {
      parse_nonempty(argv[++i], sim_scene_path);
      continue;
    }
    if (argument.starts_with(kSimScene) && argument.size() > kSimScene.size() &&
        argument[kSimScene.size()] == '=') {
      parse_nonempty(argument.substr(kSimScene.size() + 1), sim_scene_path);
      continue;
    }
    args.push_back(argv[i]);
  }
  const std::size_t count = args.size();
  const auto at = [&args](std::size_t i) { return args[i]; };

  const bool unknown_option =
      count > 1 &&
      std::any_of(args.begin() + 1, args.end(), [](const char* argument) {
        return std::string_view(argument).starts_with("--");
      });
  if (count > 4 || unknown_option || bad_idle_timeout || bad_session_id ||
      bad_option) {
    std::cerr
        << "Usage: studio_bridge "
           "[topic=/talos/telemetry] [HTTP=5800] [webroot=studio/dist]\n"
           "       [--session-id ID]     launcher session id for live "
           "registry (nonzero registers; default 0)\n"
           "       [--declared PATH]   the launcher's graph.json, served at "
           "/declared.json\n"
           "       [--manifest PATH]   the launcher's manifest.json, served at "
           "/manifest.json\n"
           "       [--sim-scene PATH]  static 3D sim scene JSON, served at "
           "/sim/scene.json\n"
           "       [--config PATH]     reads [studio] max_clients and "
           "dashboard\n"
           "       [--refusal-file PATH]  serve a launcher phase-1 refusal on "
           "/drive\n"
           "       [--refusal-reason TEXT] fallback refusal text on /drive\n"
           "       [--idle-timeout-s S]  client idle timeout, 8 to 960 "
           "(default 16)\n"
           "       [--host ADDR]         bind address (default: every "
           "interface)\n"
           "       [--sim]               simulation mode (timeshare unless "
           "TALOS_REALTIME=1)\n"
           "       [--describe]          print the --describe envelope and "
           "exit\n";
    return 2;
  }
  // SIGINT and SIGTERM request a stop and make the stop pipe readable; the
  // loop watches it, so a stop wakes the loop wherever it waits.
  talos::process::InstallStopHandlers();
  const char* topic = count > 1 ? at(1) : "/talos/telemetry";

  // The declared graph: what the launcher probed with `--describe` before it
  // spawned anything.
  //
  // This is what lets Studio tell "a node crashed before it registered" from
  // "a node is not part of this session". The registry only ever holds what did
  // start, so a name's absence from it says nothing on its own; the declared
  // graph is the other half of that comparison.
  //
  // Served verbatim and never parsed. The launcher already wrote JSON, and
  // re-emitting a document byte for byte is the one transformation that
  // cannot be subtly wrong.
  std::string declared_json;
  if (!declared_path.empty()) {
    if (ReadBoundedFile(declared_path, kMaxManifestBytes, declared_json) !=
        BoundedReadStatus::kOk) {
      // Logged once, then the bridge carries on. A viewer that cannot show
      // declared-against-actual is a much smaller failure than a bridge that
      // will not start. Under the launcher this file is written atomically
      // before anything spawns, so this path means a standalone run with a
      // wrong --declared path.
      std::cerr << "declared graph unreadable at " << declared_path
                << "; /declared.json will report it absent\n";
    }
  }
  // Port 0 asks the OS for a free port; the bound port is reported on stdout
  // once listening, so a test never hands the bridge a port it closed first.
  auto port = [](const char* s) {
    const std::string_view text{s};
    unsigned long p = 0;
    const auto [end, error] =
        std::from_chars(text.data(), text.data() + text.size(), p);
    if (error != std::errc{} || end != text.data() + text.size() || p > 65535) {
      throw std::runtime_error("invalid port");
    }
    return static_cast<std::uint16_t>(p);
  };
  // Resolved per request, not here: a webroot that does not exist (its pages
  // never built) leaves the bridge serving its feeds and answering the pages
  // with how to build them, and pages built while it runs are served at once.
  const fs::path webroot = fs::absolute(count > 3 ? at(3) : "studio/dist");
  std::string missing_pages;
  constexpr std::array<std::string_view, 2> kPages{"index.html", "drive.html"};
  for (const std::string_view page : kPages) {
    if (!LinkedOut(webroot, page).empty()) {
      std::cerr << MissingPage(webroot, page);
    } else if (std::error_code absent;
               !fs::is_regular_file(webroot / page, absent)) {
      missing_pages +=
          (missing_pages.empty() ? "" : " or ") + std::string(page);
    }
  }
  if (!missing_pages.empty()) std::cerr << MissingPage(webroot, missing_pages);
  Bridge bridge;
  bridge.topic = topic;
  bridge.session_id = session_id;
  bridge.simulation = simulation;
  bridge.refusal_mode = !refusal_file.empty() || !refusal_reason.empty();
  if (!bridge.refusal_mode) {
    // Watched by segment name, not by topic. A topic like /talos/telemetry has
    // an interior slash, which POSIX does not allow in an shm name, so RTMS
    // maps it (`ShmObjectName`) before touching the OS. The bridge attaches
    // only once the segment exists: an empty ring of its own would wait for a
    // publisher that might disagree with its layout.
    bridge.segment = ShmObjectName(topic);
    try {
      bridge.wake.emplace();
    } catch (const std::exception& e) {
      std::cerr << "no wake channel (" << e.what()
                << "); reading the topic every 1 ms\n";
    }
  }
  if (!config_path.empty()) {
    try {
      const auto robot = talos::config::ParseRobotConfig(config_path);
      bridge.max_clients = robot.studio.max_clients;
      // A layout that does not parse disables only the driver dashboard
      // (/drive answers 404, nothing is reserved): Studio stays up, and the
      // telemetry node refuses the same layout by name.
      if (!robot.studio.dashboard.empty()) {
        try {
          bridge.layout =
              talos::telemetry::ParseDashboardLayout(robot.studio.dashboard);
        } catch (const std::exception& e) {
          std::cerr << "driver dashboard disabled: " << e.what() << '\n';
        }
      }
      // The nodes the config launches: the hardware bridge, then each
      // subsystem with a `node`, critical unless it says otherwise. The drive
      // summary lists them only when there is no manifest, whose roster is
      // the launcher's own; otherwise it takes only `critical` from here.
      bridge.config_roster.push_back(
          {std::string{talos::introspect::naming::kHardwareBridgeNode}, true});
      if (const auto* subsystems = robot.toml_data["subsystems"].as_table()) {
        bridge.config_roster.reserve(subsystems->size() + 1);
        for (auto&& [key, value] : *subsystems) {
          const auto* table = value.as_table();
          if (table == nullptr || !table->contains("node")) continue;
          bridge.config_roster.push_back(
              {std::string{key.str()}, (*table)["critical"].value_or(true)});
        }
      }
    } catch (const std::exception& e) {
      if (!bridge.refusal_mode) throw;
      std::cerr << "refusal mode: ignoring unparseable config " << config_path
                << " (" << e.what() << ")\n";
    }
  }
  bridge.manifest_path = manifest_path;
  if (bridge.refusal_mode) {
    bridge.drive_summary =
        studio::DriveSummaryJson(studio::BuildRefusalDriveSummary(
            ReadManifest(refusal_file), refusal_reason));
  }
  const std::uint32_t drive_slot_count = bridge.layout
                                             ? bridge.layout->drive_clients
                                             : (bridge.refusal_mode ? 4u : 0u);
  const std::uint32_t drive_budget = bridge.layout
                                         ? bridge.layout->budget_bytes_per_s
                                         : (bridge.refusal_mode ? 24000u : 0u);
  bridge.egress = studio::BridgeEgress(studio::EgressPlan::Of(
      bridge.max_clients, drive_slot_count, drive_budget));
  if (bridge.layout) {
    bridge.layout_json = talos::telemetry::DashboardLayoutJson(*bridge.layout);
    bridge.drive_mask =
        studio::DriveMask(talos::telemetry::DriveFeedChannels(*bridge.layout));
    bridge.drive_clients = studio::DriveSlots<Socket*>(drive_slot_count);
  } else if (bridge.refusal_mode) {
    bridge.layout_json = std::string{studio::kRefusalDriveLayoutJson};
    bridge.drive_clients = studio::DriveSlots<Socket*>(drive_slot_count);
  }
  uWS::App app;
  uWS::App::WebSocketBehavior<Client> behavior{};
  behavior.maxPayloadLength = 1024;
  behavior.maxBackpressure = 512 * 1024;
  // A client that stopped answering (a laptop that dropped off the network)
  // gives up its slot within the idle timeout (kIdleTimeoutS); one that only
  // receives keeps it by answering the pings, as browsers do.
  behavior.idleTimeout = static_cast<unsigned short>(idle_timeout_s);
  behavior.sendPingsAutomatically = true;
  // Browser Origin check on WebSocket upgrades: non-browser clients (CLI,
  // studio/agent) omit Origin and stay allowed; when an Origin header is
  // present, require a single valid http(s) Origin matching the request Host
  // (or a loopback host) to reject cross-origin browser hijacks.
  const auto check_ws_origin = [](auto* response, auto* request) -> bool {
    std::string_view origin;
    int origin_count = 0;
    std::string_view host;
    int host_count = 0;
    for (const auto& [key, value] : *request) {
      if (key == "origin") {
        ++origin_count;
        origin = value;
      } else if (key == "host") {
        ++host_count;
        host = value;
      }
    }
    if (origin_count == 0) return true;
    if (origin_count == 1 && host_count == 1 &&
        studio::AllowedWebSocketOrigin(origin, host)) {
      return true;
    }
    response->writeStatus("403 Forbidden")
        ->writeHeader("Content-Type", "text/plain; charset=utf-8")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end("cross-origin WebSocket upgrade refused\n");
    return false;
  };
  behavior.upgrade = [&](auto* response, auto* request, auto* context) {
    if (!check_ws_origin(response, request)) return;
    if (bridge.clients.clients().size() >= bridge.max_clients) {
      ++bridge.refused;
      response->writeStatus("503 Studio client limit")
          ->writeHeader("Retry-After", "5")
          ->end("Studio client limit reached");
      return;
    }
    response->template upgrade<Client>(
        {}, request->getHeader("sec-websocket-key"), {},
        request->getHeader("sec-websocket-extensions"), context);
  };
  behavior.open = [&](auto* ws) {
    ws->getUserData()->pieces = std::make_unique<studio::PiecesFeed>();
    bridge.clients.Add(ws);
    const int fd = static_cast<int>(
        reinterpret_cast<std::uintptr_t>(ws->getNativeHandle()));
    const int send_buffer =
        studio::ClientSendBuffer::Bytes(bridge.client_rate());
    if (fd >= 0 && ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer,
                                sizeof send_buffer) != 0) {
      std::cerr << "client send buffer not set: " << std::strerror(errno)
                << '\n';
    }
    // The current graph at once, so the client does not open on an empty
    // system view, then the dictionary and a keyframe of the latest tick, so
    // it starts with every channel instead of waiting for the next dictionary
    // the producer schedules. That tick is as old as the last telemetry
    // received -- possibly from before telemetry stopped -- so the client
    // treats its first update as of unknown age.
    // It is offered all that in this pass, in its turn.
    bridge.pass_clients();
  };
  // A client held back by buffered output is offered what is due as soon as
  // its socket drains, in a pass: behind any client owed a turn before it,
  // so a client whose writes keep draining is not sent to twice in a turn.
  behavior.drain = [&](auto* ws) { bridge.drained(ws); };
  behavior.close = [&](auto* ws, int, std::string_view) {
    bridge.shared_reservation.Remove(ws);
    bridge.clients.Remove(ws);
  };
  // The driver dashboard's feed (README.md "Driver dashboard feed"): outside
  // max_clients, at most the layout's drive_clients, the newest evicting the
  // oldest; 404 without a layout.
  uWS::App::WebSocketBehavior<Client> drive_behavior{};
  drive_behavior.maxPayloadLength = behavior.maxPayloadLength;
  drive_behavior.maxBackpressure = behavior.maxBackpressure;
  drive_behavior.idleTimeout = behavior.idleTimeout;
  drive_behavior.sendPingsAutomatically = true;
  drive_behavior.upgrade = [&](auto* response, auto* request, auto* context) {
    if (!check_ws_origin(response, request)) return;
    if (!bridge.layout && !bridge.refusal_mode) {
      response->writeStatus("404 Not Found")->end();
      return;
    }
    response->template upgrade<Client>(
        Client{.drive = true}, request->getHeader("sec-websocket-key"), {},
        request->getHeader("sec-websocket-extensions"), context);
  };
  drive_behavior.open = [&](auto* ws) {
    if (!bridge.layout && !bridge.refusal_mode) return;
    ws->getUserData()->drive_feed.Configure(
        bridge.layout ? bridge.layout->update_hz : 5);
    // It takes the bucket of the slot it fills, so a reconnect never
    // starts from a fresh burst (studio::DriveSlots).
    if (const auto oldest = bridge.drive_clients.Admit(ws).evicted) {
      ++bridge.evicted;
      (*oldest)->end(studio::kDriveEvictedCloseCode,
                     studio::kDriveEvictedReason);
    }
    const int fd = static_cast<int>(
        reinterpret_cast<std::uintptr_t>(ws->getNativeHandle()));
    const int send_buffer = studio::ClientSendBuffer::Bytes(
        bridge.egress.plan().drive_client_bytes_per_s);
    if (fd >= 0 && ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer,
                                sizeof send_buffer) != 0) {
      std::cerr << "client send buffer not set: " << std::strerror(errno)
                << '\n';
    }
    // The dictionary, a keyframe of the layout's channels and the summary
    // at once, the summary from the registry as it is now (the refresh
    // rebuilds it while a drive client is held).
    if (!bridge.refusal_mode) bridge.refresh_system();
    bridge.pass_clients();
  };
  drive_behavior.drain = [&](auto* ws) { bridge.drained(ws); };
  drive_behavior.close = [&](auto* ws, int, std::string_view) {
    bridge.drive_clients.Remove(ws);
  };
  app.ws<Client>("/telemetry", std::move(behavior));
  app.ws<Client>("/drive", std::move(drive_behavior));
  app.get("/drive/layout.json", [&](auto* res, auto*) {
    if (!bridge.layout && !bridge.refusal_mode) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.layout_json);
  });
  app.get("/drive/summary.json", [&](auto* res, auto*) {
    if (!bridge.layout && !bridge.refusal_mode) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    if (!bridge.refusal_mode) bridge.refresh_drive_summary();
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.drive_summary);
  });
  app.get("/telemetry.json", [&](auto* res, auto*) {
    // 503 until a dictionary and an aligned frame have both arrived: an
    // empty or half-described document would read as "the robot is doing
    // nothing", which is a different statement from "not known yet".
    if (!bridge.telemetry_state.has_dictionary ||
        !bridge.telemetry_state.has_frame) {
      res->writeStatus("503 Service Unavailable")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(studio::TelemetryJson(bridge.telemetry_state,
                                    talos::introspect::monotonic_now_ns()));
  });
  app.get("/channels.json", [&](auto* res, auto*) {
    if (!bridge.telemetry_state.has_dictionary) {
      res->writeStatus("503 Service Unavailable")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(studio::ChannelsJson(bridge.telemetry_state));
  });
  app.get("/system.json", [&](auto* res, auto*) {
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(bridge.system_graph.json.empty()
                  ? std::string_view{"{}"}
                  : std::string_view{bridge.system_graph.json});
  });
  app.get("/declared.json", [&](auto* res, auto*) {
    // 404 rather than an empty document: "no declared graph was given" and "the
    // declared graph is empty" are different statements, and a viewer that
    // cannot tell them apart would draw a session with no nodes in it.
    if (declared_json.empty()) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(declared_json);
  });
  app.get("/manifest.json", [&](auto* res, auto*) {
    // Re-read on every request: the launcher atomically replaces the manifest
    // as nodes start, restart, and exit, so /manifest.json is the live view of
    // restart counts and exit status. 404 when no path was given or the file
    // is unreadable, so "no manifest" is not confused with "an empty manifest".
    std::string body;
    const BoundedReadStatus status =
        ReadBoundedFile(manifest_path, kMaxManifestBytes, body);
    if (status == BoundedReadStatus::kNotFound) {
      res->writeStatus("404 Not Found")->end();
      return;
    }
    if (status == BoundedReadStatus::kTooLarge) {
      res->writeStatus("413 Content Too Large")->end();
      return;
    }
    res->writeHeader("Content-Type", "application/json")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(body);
  });
  app.get("/sim/scene.json", [&](auto* res, auto*) {
    // Read-only static 3D scene exported once by the simulator (REQ-DEV-56,
    // REQ-SAFE-35). Served over HTTP only (0 B/s WebSocket budget), capped at
    // 256 KiB via ReadBoundedRegularFileWithStatus (rejects symlinks and empty
    // files with 404), and never cached by browsers.
    const studio::BoundedFileResult read =
        sim_scene_path.empty()
            ? studio::BoundedFileResult{studio::BoundedFileStatus::kNotFound,
                                        {}}
            : studio::ReadBoundedRegularFileWithStatus(sim_scene_path,
                                                       kMaxSimSceneBytes);
    if (read.status == studio::BoundedFileStatus::kNotFound) {
      res->writeStatus("404 Not Found")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("sim scene not found\n");
      return;
    }
    if (read.status == studio::BoundedFileStatus::kTooLarge) {
      res->writeStatus("413 Payload Too Large")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end("sim scene exceeds 256 KiB limit\n");
      return;
    }
    res->writeHeader("Content-Type", "application/json; charset=utf-8")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end(read.body);
  });
  app.get("/*", [&](auto* res, auto* req) {
    const std::string_view url = req->getUrl();
    // `/` is Studio and `/drive` the driver dashboard's page (a WebSocket
    // upgrade of /drive is the feed, above).
    const std::string_view mapped = url == "/"        ? "/index.html"
                                    : url == "/drive" ? "/drive.html"
                                                      : url;
    const studio::StaticFileResult result =
        studio::ReadStaticFile(webroot, mapped);
    if (result.status == 200) {
      res->writeHeader("Content-Type", result.content_type)
          ->writeHeader("X-Content-Type-Options", "nosniff")
          ->writeHeader("Cache-Control", result.cache_control)
          ->end(result.body);
      return;
    }
    if (result.status == 400) {
      res->writeStatus("400 Bad Request")->end();
      return;
    }
    if (result.status == 413) {
      res->writeStatus("413 Content Too Large")->end();
      return;
    }
    if (mapped == "/index.html" || mapped == "/drive.html") {
      std::error_code error;
      const fs::path root = fs::weakly_canonical(webroot, error);
      res->writeStatus("503 Service Unavailable")
          ->writeHeader("Content-Type", "text/plain; charset=utf-8")
          ->writeHeader("Cache-Control", kLiveCacheControl)
          ->end(MissingPage(error ? webroot : root, mapped.substr(1)));
      return;
    }
    res->writeStatus("404 Not Found")->end();
  });
  app.any("/*", nullptr);
  app.any("/*", [](auto* res, auto*) {
    res->writeStatus("405 Method Not Allowed")
        ->writeHeader("Allow", "GET")
        ->writeHeader("Content-Type", "text/plain; charset=utf-8")
        ->writeHeader("X-Content-Type-Options", "nosniff")
        ->writeHeader("Cache-Control", kLiveCacheControl)
        ->end("method not allowed\n");
  });
  // Exclusive: uSockets otherwise sets SO_REUSEPORT, and a second bridge of
  // the same user on this port (a developer's ./sim.sh on the robot
  // computer) would listen beside this one, the kernel splitting /drive
  // connections between two sessions. SO_REUSEADDR stays, so a restart
  // rebinds while the dead run's connections linger in TIME_WAIT.
  const int http_port = count > 2 ? port(at(2)) : 5800;
  const bool wildcard_host =
      listen_host.empty() || listen_host == "0.0.0.0" || listen_host == "::";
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
  if (listen_host.empty()) {
    app.listen(http_port, LIBUS_LISTEN_EXCLUSIVE_PORT, on_listen);
  } else {
    app.listen(listen_host, http_port, LIBUS_LISTEN_EXCLUSIVE_PORT, on_listen);
  }
  if (!listening) {
    throw std::runtime_error("cannot listen on port " +
                             std::to_string(http_port) +
                             " (another process holds it?)");
  }
  // Only claim a live registry row when supervised by a launcher (--session-id
  // nonzero) and not in refusal mode. Standalone and refusal runs leave the
  // host registry untouched, and a supervised run fails fast if claiming fails
  // instead of serving until the launcher kills it as heartbeat_missing
  // (REQ-OPS-30).
  if (bridge.session_id != 0 && !bridge.refusal_mode) {
    try {
      bridge.registration.emplace(talos::introspect::NodeRegistration::Identity{
          .name = std::string{studio::kStudioBridgeNodeName},
          .target = "//studio/bridge:studio_bridge",
          .session_id = bridge.session_id,
          .flags = simulation ? talos::introspect::kFlagSimulation : 0u,
      });
      talos::event::Registration source;
      source.id = 0;
      source.kind = talos::event::SourceKind::WATCHER;
      source.name = bridge.topic;
      source.message_bytes =
          static_cast<std::uint32_t>(talos::telemetry_wire::slot_bytes);
      source.alignment = 8;
      source.schema = talos::schema::Bytes();
      talos::event::Registration pieces;
      pieces.id = 1;
      pieces.kind = talos::event::SourceKind::FETCHER;
      pieces.name = ::sim::topics::kPieces;
      pieces.message_bytes =
          static_cast<std::uint32_t>(sizeof(::sim::GamePieces));
      pieces.alignment = static_cast<std::uint32_t>(alignof(::sim::GamePieces));
      pieces.schema = talos::schema::Of<::sim::GamePieces>();
      bridge.registration->publish(
          talos::event::Manifest{source, pieces},
          std::vector<talos::introspect::EndpointAttribute>{
              {::sim::topics::kPieces, PiecesTopic::kFlags}});
    } catch (const std::exception& e) {
      throw std::runtime_error(
          std::string{"studio_bridge: cannot claim node registry row: "} +
          e.what());
    }
  }
  // Best effort, last before entering the loop: runs at LoopTier::kObserver
  // (SCHED_FIFO 40 on Linux, QOS_CLASS_USER_INTERACTIVE on macOS) unless --sim
  // or TALOS_REALTIME=0 says otherwise (REQ-RT-08). Refusal mode serves only a
  // static error page without shared memory or a live registry row.
  if (!bridge.refusal_mode) {
    talos::process::RealtimeOutcome realtime{
        .tier = talos::process::LoopTier::kObserver};
    if (talos::process::RealtimeRequested(simulation)) {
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
