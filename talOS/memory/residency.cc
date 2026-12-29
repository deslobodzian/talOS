#include "talOS/memory/residency.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <system_error>
#include <utility>
#include <vector>

namespace talos::memory {

namespace {

// Defined once, in this file, for the reason process.h gives for
// stop_requested: a node library loaded RTLD_LOCAL must share these with
// libtalos_node.so. Heap-allocated and intentionally immortal so static
// SharedMemoryPtr destructors in other TUs never touch a destroyed mutex or
// vector during process teardown.
struct MappingState {
  std::mutex mutex;
  std::vector<std::pair<void*, std::size_t>> mappings;
};

MappingState& Mappings() {
  static auto* const state = new MappingState{};
  return *state;
}

std::atomic<bool> keep_resident{false};
std::atomic<bool> reported_late_failure{false};

std::size_t PageSize() {
  static const std::size_t page = [] {
#if defined(_WIN32)
    SYSTEM_INFO info{};
    ::GetSystemInfo(&info);
    return info.dwPageSize > 0 ? static_cast<std::size_t>(info.dwPageSize)
                               : std::size_t{4096};
#else
    const long size = ::sysconf(_SC_PAGESIZE);
    return size > 0 ? static_cast<std::size_t>(size) : std::size_t{4096};
#endif
  }();
  return page;
}

}  // namespace

int MakeResident(void* address, std::size_t size) noexcept {
  if (address == nullptr || size == 0) return 0;
  // A write fault, not a read: a read can map a shared page without write
  // permission, and the first publish would then fault anyway. OR with zero
  // changes nothing, even under a concurrent writer in another process.
  auto* bytes = static_cast<unsigned char*>(address);
  const std::size_t page = PageSize();
  for (std::size_t offset = 0;;) {
    std::atomic_ref<unsigned char>{*(bytes + offset)}.fetch_or(
        static_cast<unsigned char>(0), std::memory_order_relaxed);
    if (size - offset <= page) break;
    offset += page;
  }
  std::atomic_ref<unsigned char>{*(bytes + size - 1)}.fetch_or(
      static_cast<unsigned char>(0), std::memory_order_relaxed);
#if defined(_WIN32)
  if (::VirtualLock(address, size) != 0) return 0;
  return ::GetLastError() == ERROR_WORKING_SET_QUOTA ? ENOMEM : EPERM;
#else
  return ::mlock(address, size) == 0 ? 0 : errno;
#endif
}

Residency KeepMappingsResident() noexcept {
  Residency result;
  try {
    MappingState& state = Mappings();
    const std::scoped_lock lock{state.mutex};
    keep_resident.store(true, std::memory_order_relaxed);
    for (const auto& [address, size] : state.mappings) {
      ++result.ranges;
      result.bytes += size;
      if (const int error = MakeResident(address, size); error != 0) {
        ++result.failed;
        if (result.first_error == 0) result.first_error = error;
      }
    }
  } catch (const std::system_error& e) {
    // The mutex refused; nothing registered could be reached.
    result.first_error = e.code().value();
    result.failed = 1;
  }
  return result;
}

bool MappingsKeptResident() noexcept {
  return keep_resident.load(std::memory_order_relaxed);
}

bool LateLockRefused() noexcept {
  return reported_late_failure.load(std::memory_order_relaxed);
}

void TrackMapping(void* address, std::size_t size) {
  MappingState& state = Mappings();
  const std::scoped_lock lock{state.mutex};
  state.mappings.emplace_back(address, size);
  if (!keep_resident.load(std::memory_order_relaxed)) return;
  const int error = MakeResident(address, size);
  if (error != 0 && !reported_late_failure.exchange(true)) {
    std::fprintf(stderr,
                 "talos: shared memory mapped after realtime setup is "
                 "prefaulted but not locked (mlock: %s); further refusals "
                 "are not reported\n",
                 std::strerror(error));
  }
}

// Not caught: std::mutex::lock throws only on a broken mutex, and a stale
// entry would have KeepMappingsResident touch unmapped memory, so ending the
// process (this runs from a noexcept destructor) is the safer failure.
void UntrackMapping(void* address) noexcept {
  MappingState& state = Mappings();
  const std::scoped_lock lock{state.mutex};
  const auto found = std::find_if(
      state.mappings.begin(), state.mappings.end(),
      [address](const auto& entry) { return entry.first == address; });
  if (found != state.mappings.end()) state.mappings.erase(found);
}

}  // namespace talos::memory
