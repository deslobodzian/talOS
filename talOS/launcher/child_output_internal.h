#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace talos::launcher::detail {

// One output log a writer thread keeps open.
struct LogFile {
  int fd{-1};
  uint64_t written{0};
  bool capped{false};
  bool reported{false};
};

// A line marking `count` lost bytes, starting a line of its own.
std::string DropNote(const std::string& before, uint64_t count,
                     std::string_view why);

// Appends `bytes` to `path`'s log up to kChildOutputLogMaxBytes. Returns the
// bytes it could not write.
uint64_t WriteLog(LogFile& file, const std::string& path, std::string bytes);

// A pipe for waking a thread out of poll(): close-on-exec, relocated above
// standard descriptors (CloseOnExecPipe), and both ends nonblocking, so a
// full one already holds a wakeup.
void WakePipe(int (&fds)[2], const char* what);

void WakeUp(const int (&fds)[2]);
void DrainWakes(int reader);

}  // namespace talos::launcher::detail
