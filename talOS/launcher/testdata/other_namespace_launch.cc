// A launch's locks in another shared-memory namespace, for launcher_test's
// retention case. Run as
//   other_namespace_launch <namespace> <session dir> run|die
// it sets TALOS_SHM_NAMESPACE before anything here maps a name (ShmObjectName
// reads it once, on first use, so a process cannot change namespace after
// that), takes its namespace's session lock and the session directory's lock
// (creating the directory), prints the session lock's path on one line,
// removes that lock file (it may lie outside TEST_TMPDIR), and then, with
// `run`, holds both until its stdin ends; with `die` it exits at once, as a
// killed launcher leaves its session. Exits 1 when a lock cannot be taken.

#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>
#include <system_error>

#include "talOS/launcher/session_lock.h"

int main(int argc, char** argv) {
  if (argc != 4) return 2;
  ::setenv("TALOS_SHM_NAMESPACE", argv[1], 1);
  const std::string_view mode{argv[3]};
  if (mode != "run" && mode != "die") return 2;
  std::string error;
  const auto namespace_lock = talos::launcher::SessionLock::Acquire(error);
  std::error_code created;
  const auto session = talos::launcher::SessionDirectoryLock::Create(
      argv[2],
      [](const std::filesystem::path& path, std::error_code& failed) {
        std::filesystem::create_directories(path, failed);
      },
      created);
  if (!namespace_lock || !session) return 1;
  std::printf("%s\n", namespace_lock->path().c_str());
  std::fflush(stdout);
  ::unlink(namespace_lock->path().c_str());
  if (mode == "run") {
    char unused = 0;
    for (;;) {
      const ssize_t got = ::read(STDIN_FILENO, &unused, 1);
      if (got == 0 || (got < 0 && errno != EINTR)) break;
    }
  }
  return 0;
}
