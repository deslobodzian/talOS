#include "talOS/memory/shared_memory_ptr.h"

#if defined(_WIN32)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <cstdint>
#include <stdexcept>
#include <string>

#include "talOS/memory/residency.h"

int SharedMemoryPtr::map_ptr(const talos::memory::ShmNameLock* held,
                             void (*on_lock_wait)()) {
  if (size_ == 0) {
    throw std::invalid_argument("shared-memory size must be greater than 0");
  }
  const std::string win_name = talos::memory::Win32ShmObjectName(shm_name_);
  const std::uint64_t size64 = static_cast<std::uint64_t>(size_);
  const DWORD size_high = static_cast<DWORD>(size64 >> 32U);
  const DWORD size_low = static_cast<DWORD>(size64 & 0xFFFFFFFFULL);

  HANDLE handle = nullptr;
  for (int attempt = 0; attempt < kAttachAttempts; ++attempt) {
    if (held != nullptr) {
      mode_ = SharedMemoryMode::CREATE;
      handle = ::CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr,
                                    PAGE_READWRITE, size_high, size_low,
                                    win_name.c_str());
      if (handle != nullptr && ::GetLastError() == ERROR_ALREADY_EXISTS) {
        ::CloseHandle(handle);
        handle = nullptr;
        mode_ = SharedMemoryMode::ATTACH;
        handle =
            ::OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, win_name.c_str());
        if (handle != nullptr) break;
        if (::GetLastError() == ERROR_FILE_NOT_FOUND) continue;
        return -1;
      }
      if (handle != nullptr) break;
      return -1;
    }

    mode_ = SharedMemoryMode::ATTACH;
    handle = ::OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, win_name.c_str());
    if (handle != nullptr) break;
    if (::GetLastError() != ERROR_FILE_NOT_FOUND) return -1;

    mode_ = SharedMemoryMode::CREATE;
    creation_lock_.emplace(talos::memory::ShmNameLock::Acquire(
        shm_name_, talos::memory::kNameLockWaitAttempts, on_lock_wait));
    handle = ::CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE,
                                  size_high, size_low, win_name.c_str());
    if (handle != nullptr && ::GetLastError() == ERROR_ALREADY_EXISTS) {
      ::CloseHandle(handle);
      handle = nullptr;
      release_creation_lock();
      continue;
    }
    if (handle == nullptr) {
      release_creation_lock();
      return -1;
    }
    break;
  }

  if (handle == nullptr) return -1;

  const bool created = mode_ == SharedMemoryMode::CREATE;
  void* shm_addr = ::MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0, size_);
  if (shm_addr == nullptr) {
    ::CloseHandle(handle);
    if (created) unlink_created();
    return -1;
  }

  try {
    talos::memory::TrackMapping(shm_addr, size_);
  } catch (...) {
    ::UnmapViewOfFile(shm_addr);
    ::CloseHandle(handle);
    if (created) unlink_created();
    throw;
  }
  ptr_ = shm_addr;
  mapping_handle_ = handle;
  creating_ = created;
  return 0;
}

void SharedMemoryPtr::reset() noexcept {
  if (ptr_ != nullptr) {
    talos::memory::UntrackMapping(ptr_);
    ::UnmapViewOfFile(ptr_);
    ptr_ = nullptr;
  }
  if (mapping_handle_ != nullptr) {
    ::CloseHandle(mapping_handle_);
    mapping_handle_ = nullptr;
  }
}

#endif
