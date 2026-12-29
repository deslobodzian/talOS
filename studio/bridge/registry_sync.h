#pragma once

// Pure registry-replacement decision helper for studio_bridge's sync_registry()
// (REQ-OPS-30).
//
// On Linux (/dev/shm tmpfs), fstat() on a POSIX shm fd yields a unique
// (st_dev, st_ino) pair while our mapping pins the old inode, so matching
// identity proves the path still names the same segment with zero remap.
//
// On macOS, fstat() on a POSIX shm fd reports st_dev == 0, st_ino == 0.
// Reopening unconditionally on every 250 ms refresh would munmap/mmap the full
// registry segment at 4 Hz. Instead, once a valid mapping is open on a
// zero-inode platform, keep it pinned while its size and header capacities stay
// valid and at least one live node holds a row; reopen immediately if all live
// nodes drop (catching session end and immediate unlink+replace), and reprobe
// an empty segment at most once per kZeroInodeEmptyReprobeNs.

#include <cstdint>
#include <optional>

namespace studio::bridge_internal {

inline constexpr std::int64_t kZeroInodeEmptyReprobeNs = 1'000'000'000;

struct RegistryIdentity {
  std::uint64_t dev{0};
  std::uint64_t ino{0};
  bool valid() const noexcept { return dev != 0 || ino != 0; }
  bool operator==(const RegistryIdentity&) const = default;
};

struct RegistrySyncState {
  std::optional<RegistryIdentity> identity;
  std::int64_t mapped_size_bytes{0};
  bool had_live_nodes{false};
  std::int64_t reprobe_due_ns{0};

  void Reset() noexcept {
    identity.reset();
    mapped_size_bytes = 0;
    had_live_nodes = false;
    reprobe_due_ns = 0;
  }
};

struct RegistrySyncProbe {
  bool has_mapping{false};
  RegistryIdentity observed_identity{};
  std::int64_t observed_size_bytes{0};
  bool mapped_layout_valid{false};
  bool mapped_has_live_nodes{false};
  std::int64_t now_ns{0};
};

// Returns true when sync_registry() must drop and reopen the registry mapping.
inline bool ShouldReopenRegistry(const RegistrySyncState& state,
                                 const RegistrySyncProbe& probe) noexcept {
  if (!probe.has_mapping) return true;
  if (probe.observed_identity.valid()) {
    return !state.identity.has_value() ||
           *state.identity != probe.observed_identity;
  }
  if (probe.observed_size_bytes != state.mapped_size_bytes) return true;
  if (!probe.mapped_layout_valid) return true;
  if (state.had_live_nodes && !probe.mapped_has_live_nodes) return true;
  if (!probe.mapped_has_live_nodes && probe.now_ns >= state.reprobe_due_ns) {
    return true;
  }
  return false;
}

}  // namespace studio::bridge_internal
