#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "studio/bridge/asset_cache.h"
#include "studio/bridge/bridge_internal.h"
#include "studio/bridge/drive.h"
#include "studio/bridge/pieces.h"
#include "studio/bridge/registry_sync.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "studio/http/bounded_file.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/introspection/registry.h"
#include "talOS/rtms/rtms.h"
#include "talOS/telemetry/wire.h"

namespace studio::bridge_internal {
namespace {

namespace fs = std::filesystem;

constexpr int kMaxPortNumber = 65535;
constexpr int kMaxPiecesReadAttempts = 4;
constexpr unsigned kMaxQueuePagesPerPass = 256;
constexpr int kMaxWakeArmAttempts = 3;
constexpr std::int64_t kRefusalMaxWakeIntervalNs = 1'000'000'000;

}  // namespace

// On macOS/BSD, uSockets sets SO_REUSEADDR on explicit ports (port != 0),
// which lets a wildcard `[::]:port` bind succeed alongside an active
// `127.0.0.1:port` or `[::1]:port` listener; the kernel then routes loopback
// traffic to the specific listener instead of the bridge (REQ-OPS-34).
// Probing each loopback address with SO_REUSEADDR and without SO_REUSEPORT
// still allows TIME_WAIT reuse while failing EADDRINUSE against any active
// listener on that address.
bool LoopbackPortHeld(int port) {
  if (port <= 0 || port > kMaxPortNumber) return false;
#ifdef _WIN32
  static const bool wsa_ok = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  (void)wsa_ok;
  const auto probe = [](int family, const sockaddr* address, socklen_t length) {
    const SOCKET fd = ::socket(family, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) return false;
    if (family == AF_INET6) {
      const int v6only = 1;
      ::setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY,
                   reinterpret_cast<const char*>(&v6only), sizeof v6only);
    }
    const int reuse = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR,
                 reinterpret_cast<const char*>(&reuse), sizeof reuse);
    const bool held =
        ::bind(fd, address, length) != 0 && ::WSAGetLastError() == WSAEADDRINUSE;
    ::closesocket(fd);
    return held;
  };
#else
  const auto probe = [](int family, const sockaddr* address, socklen_t length) {
    const ScopedFd fd{::socket(family, SOCK_STREAM, 0)};
    if (!fd.valid()) return false;
    if (family == AF_INET6) {
      const int v6only = 1;
      ::setsockopt(fd.get(), IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof v6only);
    }
    const int reuse = 1;
    ::setsockopt(fd.get(), SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse);
    return ::bind(fd.get(), address, length) != 0 && errno == EADDRINUSE;
  };
#endif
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

#ifndef _WIN32
int OpenShmReadOnly(const std::string& segment) {
  int fd = -1;
  do {
    fd = ::shm_open(segment.c_str(), O_RDONLY, 0);
  } while (fd < 0 && errno == EINTR);
  return fd;
}
#endif

std::string ReadManifest(const std::string& path) {
  auto result = studio::http::ReadBoundedFile(path, kMaxManifestBytes);
  if (result.status != studio::http::BoundedFileStatus::kOk) {
    return {};
  }
  return std::move(result.body);
}

// The id of the segment the shared-memory name `segment` holds now, or
// nullopt while there is none or its creator has not finished initializing
// it. Maps only the header, read-only, and keeps nothing open.
std::optional<std::uint64_t> SegmentId(const std::string& segment) {
#ifdef _WIN32
  const std::string win_name = talos::memory::Win32ShmObjectName(segment);
  HANDLE mapping = ::OpenFileMappingA(FILE_MAP_READ, FALSE, win_name.c_str());
  if (mapping == nullptr) return std::nullopt;
  std::optional<std::uint64_t> id;
  void* mapped = ::MapViewOfFile(mapping, FILE_MAP_READ, 0, 0,
                                 sizeof(RTMSHeader));
  if (mapped != nullptr) {
    const auto* header = static_cast<const RTMSHeader*>(mapped);
    if (header->magic.load(std::memory_order_acquire) == kRtmsMagic) {
      id = header->segment_id;
    }
    ::UnmapViewOfFile(mapped);
  }
  ::CloseHandle(mapping);
  return id;
#else
  const ScopedFd opened{OpenShmReadOnly(segment)};
  if (!opened.valid()) return std::nullopt;
  std::optional<std::uint64_t> id;
  struct stat status {};
  // A segment still being sized is shorter than its header; mapping past
  // its end would fault on the first read.
  if (::fstat(opened.get(), &status) == 0 &&
      status.st_size >= static_cast<off_t>(sizeof(RTMSHeader))) {
    void* mapped = ::mmap(nullptr, sizeof(RTMSHeader), PROT_READ, MAP_SHARED,
                          opened.get(), 0);
    if (mapped != MAP_FAILED) {
      const auto* header = static_cast<const RTMSHeader*>(mapped);
      if (header->magic.load(std::memory_order_acquire) == kRtmsMagic) {
        id = header->segment_id;
      }
      ::munmap(mapped, sizeof(RTMSHeader));
    }
  }
  return id;
#endif
}

PiecesTopic::~PiecesTopic() { detach(); }

void PiecesTopic::detach() {
  if (!queue) return;
  queue->release_reader(reader);
  queue.reset();
}

void PiecesTopic::attach(std::uint64_t id,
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

void PiecesTopic::check(const std::optional<talos::WakeReceiver>& wake) {
  const auto id = SegmentId(segment);
  if (!id || (queue && *id == segment_id)) return;
  attach(*id, wake);
}

void PiecesTopic::read() {
  if (!queue) return;
  for (int attempt = 0; attempt < kMaxPiecesReadAttempts; ++attempt) {
    MessageInfo info;
    const auto result = queue->read_next(reader, frame, info);
    if (result == ReadResult::TORN) {
      ++dropped;
      continue;
    }
    if (result != ReadResult::OK) return;
    ::sim::GamePieces message;
    std::memcpy(&message, frame.data(), sizeof(message));
    if (IngestPieces(state, message)) {
      ++events;
    } else {
      ++dropped;
    }
  }
}

Bridge::~Bridge() {
  assets.Stop();
  disabled_writes.Detach();
  detach();
}

void Bridge::report_registration() {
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
  disabled_writes.ReportRegistration(*registration, 2);
  registration->end_sample();
}

void Bridge::detach() {
  if (!queue) return;
  queue->release_reader(reader);
  queue.reset();
}

bool Bridge::attach(std::uint64_t id) {
  try {
    // A reader's policy only decides whether it may take the slot the
    // writer is about to reuse; overwrite is right for any publisher.
    RTMSQueue next(topic, talos::telemetry_wire::slot_bytes,
                   kTelemetrySlotAlignmentBytes, talos::schema::Bytes(),
                   talos::telemetry_wire::slot_count,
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

void Bridge::check_segment() {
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

void Bridge::watch(std::int64_t now_ns) {
  if (now_ns < schedule.check_due_ns) return;
  check_segment();
  pieces.check(wake);
  disabled_writes.CheckSegments(wake);
  schedule.check_due_ns = now_ns + (queue ? kAttachedCheckNs : kWaitingCheckNs);
}

double Bridge::client_rate() const {
  return egress.plan().programmer_client_bytes_per_s;
}

bool Bridge::affordable(Socket* client, std::size_t framed_bytes,
                        std::int64_t now, ClientFeeds::Feed feed,
                        std::size_t own_room) {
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
  return AffordProgrammerSend(shared_reservation, egress, schedule, client,
                              *budget, framed_bytes, own_room, feed, now,
                              client->getBufferedAmount() != 0, held);
}

EgressBudget* Bridge::budget_of(Socket* client) {
  Client* data = client->getUserData();
  return data->drive ? drive_clients.Budget(client) : &data->budget;
}

bool Bridge::send_now(Socket* client, std::string_view bytes,
                      uWS::OpCode opcode) {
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

bool Bridge::pump(Socket* client, std::int64_t now_ns) {
  // Every successful send is charged to egress_bytes (send_now).
  const std::uint64_t charged = egress_bytes;
  Client* data = client->getUserData();
  if (data->drive) {
    data->drive_feed.Pump(
        drive_summary, telemetry_state, drive_mask.For(telemetry_state), now_ns,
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
  const std::size_t pieces_room = data->pieces
                                      ? PiecesRoom(data->feeds, telemetry_state,
                                                   *data->pieces, pieces.state)
                                      : 0;
  data->feeds.Pump(
      system_graph, telemetry_state, now_ns, client_rate(),
      [this, client, now_ns](std::size_t framed_bytes, ClientFeeds::Feed feed,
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
  PumpPieces(
      data->feeds, telemetry_state, *data->pieces, pieces.state, now_ns,
      client_rate(),
      [this, client, now_ns](std::size_t framed_bytes) {
        return affordable(client, framed_bytes, now_ns,
                          ClientFeeds::Feed::kPieces);
      },
      [this, client](std::string_view message) {
        return send_now(client, message, uWS::OpCode::BINARY);
      });
  // A message waiting on its allowance is due when the allowance covers it.
  schedule.Deferred(now_ns, data->pieces->wait_ns());
  return egress_bytes != charged;
}

void Bridge::pass_clients() {
  const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
  for (Socket* client : drive_clients.clients()) pump(client, now_ns);
  shared_reservation.Pass(clients, now_ns, [this, now_ns](Socket* client) {
    return pump(client, now_ns);
  });
}

void Bridge::drained(Socket* client) {
  const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
  if (client->getUserData()->drive) {
    pump(client, now_ns);
    return;
  }
  shared_reservation.Pass(clients, now_ns, [this, now_ns](Socket* offered) {
    return pump(offered, now_ns);
  });
}

void Bridge::refresh_drive_summary() {
  const AssetSnapshot manifest = assets.ManifestSnapshot();
  drive_summary = DriveSummaryJson(BuildDriveSummary(
      config_roster, registry_read ? &registry_nodes : nullptr,
      manifest.ok() ? manifest.view() : std::string_view{}));
}

void Bridge::sync_registry() {
  const std::int64_t now_ns = talos::introspect::monotonic_now_ns();
#ifdef _WIN32
  const std::string win_name =
      talos::memory::Win32ShmObjectName(registry_segment);
  HANDLE before = ::OpenFileMappingA(FILE_MAP_READ, FALSE, win_name.c_str());
  if (before == nullptr) {
    registry.reset();
    registry_sync.Reset();
    return;
  }
  const RegistryIdentity current{};
  const auto observed_size =
      static_cast<std::int64_t>(sizeof(talos::introspect::RegistryHeader));
  RegistrySyncProbe probe{
      .has_mapping = registry.has_value(),
      .observed_identity = current,
      .observed_size_bytes = observed_size,
      .now_ns = now_ns,
  };
  if (registry) {
    probe.mapped_layout_valid =
        registry->node_capacity() > 0 && registry->source_capacity() > 0;
    probe.mapped_has_live_nodes = !registry->held_rows().empty();
  }
  if (!ShouldReopenRegistry(registry_sync, probe)) {
    ::CloseHandle(before);
    registry_sync.had_live_nodes = probe.mapped_has_live_nodes;
    return;
  }
  registry.reset();
  registry_sync.Reset();
  auto opened = talos::introspect::RegistryReader::open();
  ::CloseHandle(before);
  if (!opened) return;
  registry = std::move(opened);
  registry_sync.mapped_size_bytes = observed_size;
  registry_sync.had_live_nodes = !registry->held_rows().empty();
  registry_sync.reprobe_due_ns = now_ns + kZeroInodeEmptyReprobeNs;
#else
  const ScopedFd before{OpenShmReadOnly(registry_segment)};
  if (!before.valid()) {
    registry.reset();
    registry_sync.Reset();
    return;
  }
  struct stat before_stat {};
  if (::fstat(before.get(), &before_stat) != 0 ||
      before_stat.st_size <
          static_cast<off_t>(sizeof(talos::introspect::RegistryHeader))) {
    registry.reset();
    registry_sync.Reset();
    return;
  }
  const RegistryIdentity current{static_cast<std::uint64_t>(before_stat.st_dev),
                                 static_cast<std::uint64_t>(before_stat.st_ino)};
  RegistrySyncProbe probe{
      .has_mapping = registry.has_value(),
      .observed_identity = current,
      .observed_size_bytes = static_cast<std::int64_t>(before_stat.st_size),
      .now_ns = now_ns,
  };
  if (registry && !current.valid()) {
    probe.mapped_layout_valid =
        registry->node_capacity() > 0 && registry->source_capacity() > 0;
    probe.mapped_has_live_nodes = !registry->held_rows().empty();
  }
  if (!ShouldReopenRegistry(registry_sync, probe)) {
    if (!current.valid()) {
      registry_sync.had_live_nodes = probe.mapped_has_live_nodes;
    }
    return;
  }

  // Reopen while `before` pins the observed inode so an unlink+recreate
  // cannot recycle (st_dev, st_ino) underneath RegistryReader::open().
  registry.reset();
  registry_sync.Reset();
  auto opened = talos::introspect::RegistryReader::open();
  if (!opened) return;
  registry = std::move(opened);
  registry_sync.mapped_size_bytes =
      static_cast<std::int64_t>(before_stat.st_size);

  if (!current.valid()) {
    registry_sync.had_live_nodes = !registry->held_rows().empty();
    registry_sync.reprobe_due_ns = now_ns + kZeroInodeEmptyReprobeNs;
    return;
  }
  const ScopedFd after{OpenShmReadOnly(registry_segment)};
  struct stat after_stat {};
  if (after.valid() && ::fstat(after.get(), &after_stat) == 0 &&
      RegistryIdentity{static_cast<std::uint64_t>(after_stat.st_dev),
                       static_cast<std::uint64_t>(after_stat.st_ino)} ==
          current) {
    registry_sync.identity = current;
  }
#endif
}

void Bridge::refresh_system() {
  sync_registry();

  SystemGraphInput input;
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
  if (input.registry_available) {
    disabled_writes.ObserveRegistryNodes(registry_nodes);
  } else {
    disabled_writes.ObserveRegistryUnavailable(input.monotonic_ns);
  }
  if (layout && !drive_clients.clients().empty()) refresh_drive_summary();

  // The bridge is a participant, not a neutral observer: it holds a reader
  // slot on the telemetry topic. Replace its own live registry row with
  // self(), which carries exact forwarded/lapped/sequence counters and keeps
  // studio_bridge visible even when the registry is unavailable, without
  // duplicating studio_bridge in /system.json.
#ifdef _WIN32
  const auto own_pid = static_cast<std::uint64_t>(::GetCurrentProcessId());
#else
  const auto own_pid = static_cast<std::uint64_t>(::getpid());
#endif
  std::erase_if(
      input.nodes, [own_pid](const talos::introspect::NodeSnapshot& node) {
        return node.pid == own_pid && node.name == kStudioBridgeNodeName;
      });
  input.nodes.push_back(self());

  system_graph = BuildSystemGraph(input);
}

talos::introspect::NodeSnapshot Bridge::self() const {
  talos::introspect::NodeSnapshot node;
  node.name = kStudioBridgeNodeName;
  node.target = "//studio/bridge:studio_bridge";
#ifdef _WIN32
  node.pid = static_cast<std::uint64_t>(::GetCurrentProcessId());
#else
  node.pid = static_cast<std::uint64_t>(::getpid());
#endif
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
  disabled_writes.AppendSelfSources(node, 2);
  return node;
}

void Bridge::read_queue() {
  backlog = false;
  if (!queue) return;
  // Bound work so HTTP and client socket processing cannot starve.
  for (unsigned count = 0;; ++count) {
    if (count == kMaxQueuePagesPerPass) {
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
    if (!IngestTelemetry(telemetry_state, bytes,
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

void Bridge::service(std::int64_t now_ns) {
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
      if (attempt + 1 >= kMaxWakeArmAttempts) {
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
      if (attempt + 1 >= kMaxWakeArmAttempts) {
        backlog = true;
        break;
      }
      pieces.read();
    }
  }
  // Opt-in disabled-only write observers (/hw/state, /hw/state/driver_station,
  // /talos/status/tuning, /autonomous/state); no-op when writes are disabled.
  disabled_writes.Poll(RtmsMonotonicNowNs());
  disabled_writes.ArmWakes(wake, backlog);
  // Every pass, not only on a new tick: a pass woken by the budget's refill
  // or a client's heartbeat (next_wake_ns) sends what is due.
  pass_clients();
  ++loop_passes;
  report_registration();
}

std::int64_t Bridge::next_wake_ns(std::int64_t now_ns) const {
  if (refusal_mode) {
    std::int64_t due = now_ns + kRefusalMaxWakeIntervalNs;
    const auto consider = [&due, now_ns](std::int64_t candidate_ns) {
      if (candidate_ns > now_ns && candidate_ns < due) due = candidate_ns;
    };
    if (schedule.retry_ns != kNeverNs) {
      due = std::min(
          due, std::max(schedule.retry_ns, now_ns + WakeSchedule::kFallbackNs));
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
  if (schedule.retry_ns != kNeverNs && schedule.retry_ns <= now_ns) {
    due = std::min(due, now_ns + WakeSchedule::kFallbackNs);
  }
  return due;
}

}  // namespace studio::bridge_internal
