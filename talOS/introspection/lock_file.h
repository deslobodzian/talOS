#pragma once

// The lock-file helpers (directory, path, open, current-file check, touch)
// that the registry's writer lock and the launcher's session lock use. They
// live in talOS/memory/lock_file.h, below every layer that takes a lock file,
// because the shared-memory mapping takes one per topic name too; this header
// re-exports them under talos::introspect for those two locks.

#include "talOS/memory/lock_file.h"

namespace talos::introspect {

using talos::memory::DescribeOwner;
using talos::memory::kLockFileMode;
using talos::memory::LockDirectory;
using talos::memory::LockFileExclusive;
using talos::memory::LockFileIsCurrent;
using talos::memory::LockFilePath;
using talos::memory::OpenLockFile;
using talos::memory::TouchLockFile;

}  // namespace talos::introspect
