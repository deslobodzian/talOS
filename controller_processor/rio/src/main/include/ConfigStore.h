#pragma once

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>

#ifdef _WIN32
#include <thread>
#else
#include <pthread.h>
#endif

#include "hardware/config.h"
#include "hardware/config_wire.h"
#include "hardware/gateway.h"

// The RoboRIO's copy of the last acknowledged hardware configuration, so a
// reboot (a brownout mid-match) drives again without waiting for the companion
// to push it.
namespace talos::rio {

// The persisted configuration, or nullopt when the file is missing, was
// written under another protocol version or before the file carried one, or
// fails its CRC, decoding, ceilings or validation (hardware::
// LoadPersistedConfig). Such a file is never migrated: the RoboRIO boots
// unconfigured and waits for the bridge's push.
std::optional<hardware::Config> LoadConfigFile(const std::string& path);

// Where the configuration is persisted. Save() writes durably and
// atomically: a synced temporary file is renamed over the path and the
// directory is synced, so a power loss leaves the previous file or the new
// one, never a torn one.
class ConfigFile {
 public:
  // Builds every path a save needs, so Save() allocates nothing.
  explicit ConfigFile(std::string path);

  // Writes `persisted` (hardware::PersistedConfig: a magic and protocol
  // version, the config wire bytes, then a CRC32 of all three). Blocks on
  // storage (two fsyncs): never call it from the loop thread; ConfigPersister
  // runs it on a thread of its own. Off Windows it makes system calls only
  // (open, write, fsync, close, rename, unlink) and allocates and frees
  // nothing; desktop simulation on Windows, which has no fsync, writes through
  // the standard library.
  bool Save(std::span<const uint8_t> persisted) const;

 private:
  std::string path_;
  std::string temporary_;
  std::string directory_;
};

// Starts restoring the persisted configuration on the backend's configure
// worker and returns it, or nullopt when none was started. It never waits for
// device traffic, so robot code reports ready at once; until the worker
// finishes the gateway is unconfigured, refuses every command and drives
// nothing.
std::optional<hardware::Config> BeginRestore(hardware::Gateway& gateway,
                                             const std::string& path);

// Persists acknowledged hardware configs asynchronously off the loop thread
// (see README.md).
//
// Three preallocated slots (unsaved/pending/saving) swap by index under
// `mutex_` with zero runtime allocation/free. The loop thread only try-locks
// `mutex_` and hands over new configs on disabled ticks (REQ-CONTRACT-06); the
// saver thread never holds `mutex_` across `save`. Newest config always wins.
class ConfigPersister {
 public:
  // Writes one persisted config blob on the saver thread; must not allocate or
  // free. Returns true once durable on disk.
  using Save = std::function<bool(std::span<const uint8_t> persisted)>;

  // `on_disk_id`: ConfigurationId already on disk (0 if none).
  ConfigPersister(Save save, uint64_t on_disk_id);
  ~ConfigPersister();
  ConfigPersister(const ConfigPersister&) = delete;
  ConfigPersister& operator=(const ConfigPersister&) = delete;

  // Starts the nice-19 saver thread (call before loop raises to SCHED_FIFO, or
  // rely on SCHED_RESET_ON_FORK). Throws std::system_error on failure.
  void Start();
  // Flushes any newest unsaved config and joins the saver thread (unbounded
  // join across fsync; call only after the loop stopped and outputs are
  // neutral).
  void Stop();

  // Loop thread (lock-free, zero-alloc): encodes acknowledged config into the
  // preallocated unsaved slot.
  void Acknowledged(const hardware::Config& config);

  // Loop thread, every tick (try-lock only, zero-alloc): collects finished
  // saves, hands over newest unsaved config when `disabled`, and returns the
  // failed-save count since the last collection.
  uint32_t Tick(bool disabled);

 private:
  // Test-only access to mutex_ so tests can hold it deterministically while
  // verifying Tick() never blocks on it (REQ-CONTRACT-06).
  friend struct ConfigPersisterTestPeer;

  // One configuration's ConfigurationId and persisted bytes in fixed storage.
  struct Persisted {
    uint64_t id{0};
    std::size_t size{0};
    std::array<uint8_t, hardware::kMaxPersistedConfigSize> bytes{};
    std::span<const uint8_t> span() const noexcept {
      return {bytes.data(), size};
    }
  };

  void Run();
#ifndef _WIN32
  static void* RunThread(void* persister);
#endif

  const Save save_;
  // Three disjoint preallocated slots (allocated once in the constructor) so
  // unsaved_, pending_, and saving_ hand over by index swap with zero
  // allocation, zero free, and zero 10 KB copy under mutex_.
  std::unique_ptr<std::array<Persisted, 3>> slots_;

  // Loop-thread state.
  std::size_t unsaved_slot_{0};
  bool has_unsaved_{false};
  // The ConfigurationId the file holds as of the last results collected.
  uint64_t on_disk_id_;
  // Handed over and not yet collected as finished.
  uint64_t outstanding_{0};
  uint64_t collected_finished_{0};
  uint64_t collected_failed_{0};

  // Shared, under mutex_.
  std::mutex mutex_;
  std::condition_variable wake_;
  std::size_t pending_slot_{1};
  bool has_pending_{false};
  uint64_t finished_{0};
  uint64_t failed_{0};
  uint64_t saved_id_;
  bool stop_{false};

  // Saver-thread state: the slot currently being written outside mutex_.
  std::size_t saving_slot_{2};

  bool started_{false};
#ifdef _WIN32
  std::thread thread_;
#else
  // Not std::thread: its start state is freed by the new thread as it exits.
  pthread_t thread_{};
#endif
};

}  // namespace talos::rio
