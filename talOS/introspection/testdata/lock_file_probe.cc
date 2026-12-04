// For lock_file_test: prints talos::introspect::LockFilePath(
// ShmObjectName(topic)) for `lock_file_probe <topic>`, using this process's
// TALOS_SHM_NAMESPACE and TEST_TMPDIR environment.
#include <iostream>

#include "talOS/introspection/lock_file.h"
#include "talOS/memory/shared_memory_ptr.h"

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  std::cout << talos::introspect::LockFilePath(ShmObjectName(argv[1])) << '\n';
  return 0;
}
