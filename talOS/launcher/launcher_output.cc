#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <io.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "talOS/launcher/child_output.h"
#include "talOS/launcher/child_output_internal.h"
#include "talOS/process/signals_blocked.h"

namespace talos::launcher {
namespace {

#ifndef _WIN32
// Lowest descriptor number above stdin/stdout/stderr for duplicated standard
// stream copies so fd 0/1/2 cannot be reused underneath the descriptor writer.
constexpr int kMinNonStdFd = 3;
#endif

}  // namespace

// Everything the writer threads touch.
struct LauncherOutput::State {
  // One real descriptor: 1, or 2 unless it is the same file as 1, whose
  // lines then share 1's queue and keep their order.
  struct Descriptor {
#ifdef _WIN32
    HANDLE handle{INVALID_HANDLE_VALUE};
#else
    int fd{-1};           // A close-on-exec copy; -1 when unusable.
#endif
    std::size_t chunk{};  // Bytes per write (PIPE_BUF for a pipe or socket).
    const char* name{""};
    // Under mutex:
    std::string pending;
    uint64_t dropped{0};   // Since the writer last took `pending`.
    std::size_t taken{0};  // Taken by the writer and not yet written.
    bool closed{false};
  };

  State() = default;
  // Only once no thread holds it: a writer left inside a write() keeps its
  // descriptor open, so the number is never reused under it.
  ~State() {
#ifdef _WIN32
    for (Descriptor& descriptor : descriptors) {
      if (descriptor.handle != INVALID_HANDLE_VALUE &&
          descriptor.handle != nullptr) {
        ::CloseHandle(descriptor.handle);
      }
    }
#else
    for (Descriptor& descriptor : descriptors)
      if (descriptor.fd >= 0) ::close(descriptor.fd);
    for (const int fd : wake)
      if (fd >= 0) ::close(fd);
#endif
  }
  State(const State&) = delete;
  State& operator=(const State&) = delete;

  // Appends `size` bytes written to std::cout (fd 1) or std::cerr and
  // std::clog (fd 2) to that descriptor's buffer and to talos.log's.
  void Say(int fd, const char* data, std::size_t size);

  // Node output for descriptor 1 only.
  void Echo(std::string_view bytes);

  // Appends to `to` up to the buffer bound; returns the bytes dropped.
  static std::size_t Append(std::string& to, const char* data,
                            std::size_t size);

  // A full wake pipe already holds a wakeup.
  void Wake() {
#ifdef _WIN32
    desc_wake.notify_one();
#else
    detail::WakeUp(wake);
#endif
  }

  // Under mutex: puts in talos.log's buffer how many bytes each descriptor
  // never took.
  void NoteUnwritten();

  // Under mutex: appends launcher output to talos.log's buffer, and once it
  // ends a line, the notes held for that line's end.
  void AppendToFile(std::string_view bytes);

  // Under mutex: a note about one of the launcher's streams, one whole line,
  // for talos.log: at once when no line is in progress there, else held
  // until that line ends (AppendToFile), at the latest until Stop
  // (FlushHeldNotes). Without talos.log, none.
  void NoteInFile(const std::string& line);

  // Under mutex: writes the held notes, ending a line still in progress.
  void FlushHeldNotes();

  // Writes the descriptors' buffers, waiting on poll() for each to take
  // more; its poll() never waits past the stop's linger.
  void DescriptorLoop();

  // Writes talos.log's buffer until the stop has let it finish and nothing
  // is left.
  void FileLoop();

  // Descriptor 2's lines go to `descriptors[target[1]]`.
  Descriptor descriptors[2];
  std::size_t target[2]{0, 1};
  int wake[2]{-1, -1};
  std::mutex mutex;
#ifdef _WIN32
  std::condition_variable desc_wake;
#endif
  std::condition_variable file_wake;
  std::condition_variable writer_ended;
  // Guarded by mutex:
  std::string file_path;
  std::string file_pending;
  uint64_t file_dropped{0};
  // The last byte given to talos.log's buffer did not end a line.
  bool file_line_open{false};
  // Notes waiting for that line to end (NoteInFile).
  std::string file_held_notes;
  bool stopping{false};
  std::chrono::milliseconds linger{0};
  Clock::time_point give_up{};
  bool descriptors_ended{false};  // DescriptorLoop has returned.
  bool abandoned{false};          // Stop stopped waiting for it.
  bool file_done{false};          // FileLoop may end once it is empty.
};

LauncherOutput::Sink::int_type LauncherOutput::Sink::overflow(int_type c) {
  if (traits_type::eq_int_type(c, traits_type::eof()))
    return traits_type::not_eof(c);
  const char byte = traits_type::to_char_type(c);
  state_.Say(fd_, &byte, 1);
  return c;
}

std::streamsize LauncherOutput::Sink::xsputn(const char* data,
                                             std::streamsize size) {
  if (size > 0) state_.Say(fd_, data, static_cast<std::size_t>(size));
  return size;
}

LauncherOutput::LauncherOutput()
    : state_{std::make_shared<State>()}, out_{*state_, 1}, err_{*state_, 2} {
  State& state = *state_;
#ifdef _WIN32
  constexpr DWORD kStdHandles[2] = {STD_OUTPUT_HANDLE, STD_ERROR_HANDLE};
  HANDLE raw_handles[2]{INVALID_HANDLE_VALUE, INVALID_HANDLE_VALUE};
  for (std::size_t i = 0; i < 2; ++i) {
    State::Descriptor& descriptor = state.descriptors[i];
    descriptor.name = i == 0 ? "stdout" : "stderr";
    raw_handles[i] = ::GetStdHandle(kStdHandles[i]);
    if (raw_handles[i] != INVALID_HANDLE_VALUE && raw_handles[i] != nullptr) {
      HANDLE dup = INVALID_HANDLE_VALUE;
      if (::DuplicateHandle(::GetCurrentProcess(), raw_handles[i],
                            ::GetCurrentProcess(), &dup, 0, FALSE,
                            DUPLICATE_SAME_ACCESS)) {
        descriptor.handle = dup;
      }
    }
    descriptor.closed = descriptor.handle == INVALID_HANDLE_VALUE ||
                        descriptor.handle == nullptr;
    descriptor.chunk = std::numeric_limits<std::size_t>::max();
  }
  if (!state.descriptors[0].closed && !state.descriptors[1].closed &&
      raw_handles[0] == raw_handles[1]) {
    state.target[1] = 0;
    ::CloseHandle(state.descriptors[1].handle);
    state.descriptors[1].handle = INVALID_HANDLE_VALUE;
    state.descriptors[1].closed = true;
  }
#else
  // Probe and duplicate standard descriptors before opening the wake pipe so
  // closed fd 0/1/2 can never be hijacked as stdout or stderr.
  struct stat seen[2]{};
  for (std::size_t i = 0; i < 2; ++i) {
    State::Descriptor& descriptor = state.descriptors[i];
    descriptor.name = i == 0 ? "stdout" : "stderr";
    const int fd = static_cast<int>(i) + 1;
    // Its own copy: the descriptor number cannot be reused under it.
    descriptor.fd = ::fstat(fd, &seen[i]) == 0
                        ? ::fcntl(fd, F_DUPFD_CLOEXEC, kMinNonStdFd)
                        : -1;
    descriptor.closed = descriptor.fd < 0;
    const mode_t type = seen[i].st_mode & S_IFMT;
    // A pipe that poll() calls writable takes PIPE_BUF bytes without
    // blocking (Linux: a free page; macOS: PIPE_BUF free), unless another
    // process writes to it in between. A socket or a terminal may take less
    // and block on the rest, which Stop does not wait for. A file takes
    // what it is given.
    descriptor.chunk = type == S_IFIFO || type == S_IFSOCK || type == S_IFCHR
                           ? std::size_t{PIPE_BUF}
                           : std::numeric_limits<std::size_t>::max();
  }
  if (!state.descriptors[0].closed && !state.descriptors[1].closed &&
      seen[0].st_dev == seen[1].st_dev && seen[0].st_ino == seen[1].st_ino) {
    // `2>&1`, a terminal: one queue keeps stdout's and stderr's lines in
    // the order they were written.
    state.target[1] = 0;
    ::close(state.descriptors[1].fd);
    state.descriptors[1].fd = -1;
    state.descriptors[1].closed = true;
  }
  detail::WakePipe(state.wake, "launcher output wake pipe");
#endif
  try {
    const process::SignalsBlocked blocked;
    descriptor_writer_ =
        std::thread{[held = state_] { held->DescriptorLoop(); }};
    file_writer_ = std::thread{[held = state_] { held->FileLoop(); }};
  } catch (...) {
    Stop(std::chrono::milliseconds{0});
    throw;
  }
  std::cout.clear();
  std::cerr.clear();
  std::clog.clear();
  previous_[0] = std::cout.rdbuf(&out_);
  previous_[1] = std::cerr.rdbuf(&err_);
  previous_[2] = std::clog.rdbuf(&err_);
}

LauncherOutput::~LauncherOutput() { Stop(); }

void LauncherOutput::Record(const std::string& path) {
  const std::lock_guard lock{state_->mutex};
  state_->file_path = path;
}

void LauncherOutput::Echo(std::string_view bytes) { state_->Echo(bytes); }

void LauncherOutput::State::Echo(std::string_view bytes) {
  {
    const std::lock_guard lock{mutex};
    Descriptor& out = descriptors[0];
    if (!out.closed)
      out.dropped += Append(out.pending, bytes.data(), bytes.size());
  }
  Wake();
}

void LauncherOutput::State::Say(int fd, const char* data, std::size_t size) {
  {
    const std::lock_guard lock{mutex};
    Descriptor& to = descriptors[target[fd == 1 ? 0 : 1]];
    if (!to.closed) to.dropped += Append(to.pending, data, size);
    if (!file_path.empty()) AppendToFile({data, size});
  }
  file_wake.notify_one();
  Wake();
}

void LauncherOutput::State::AppendToFile(std::string_view bytes) {
  if (bytes.empty()) return;
  file_dropped += Append(file_pending, bytes.data(), bytes.size());
  file_line_open = bytes.back() != '\n';
  if (file_line_open || file_held_notes.empty()) return;
  file_dropped +=
      Append(file_pending, file_held_notes.data(), file_held_notes.size());
  file_held_notes.clear();
}

void LauncherOutput::State::NoteInFile(const std::string& line) {
  if (file_path.empty()) return;
  if (file_line_open) {
    file_held_notes += line;
  } else {
    AppendToFile(line);
  }
}

void LauncherOutput::State::FlushHeldNotes() {
  if (file_held_notes.empty()) return;
  if (file_line_open) AppendToFile("\n");
  // Ending the line wrote them.
  if (!file_held_notes.empty()) AppendToFile(std::string{file_held_notes});
  file_held_notes.clear();
}

std::size_t LauncherOutput::State::Append(std::string& to, const char* data,
                                          std::size_t size) {
  const std::size_t room =
      kChildOutputBufferBytes - std::min(kChildOutputBufferBytes, to.size());
  const std::size_t kept = std::min(size, room);
  to.append(data, kept);
  return size - kept;
}

void LauncherOutput::State::NoteUnwritten() {
  for (const Descriptor& descriptor : descriptors) {
    if (descriptor.closed) continue;
    const uint64_t left =
        descriptor.taken + descriptor.pending.size() + descriptor.dropped;
    if (left == 0 || file_path.empty()) continue;
    // The chunk a write is still inside may yet be delivered: `left` is an
    // upper bound. The count stays first, where session_report reads it.
    const std::string in_write =
        descriptor.taken == 0
            ? std::string{}
            : ", at most: the last " + std::to_string(descriptor.taken) +
                  " were in a write that may still deliver them";
    const std::string line =
        "[launcher] " + std::to_string(left) + " bytes for the launcher's " +
        descriptor.name + " were not written" + in_write +
        "; it did not drain within " + std::to_string(linger.count()) +
        " ms of the end\n";
    NoteInFile(line);
  }
}

void LauncherOutput::Stop(std::chrono::milliseconds linger) {
  if (stopped_) return;
  stopped_ = true;
  State& state = *state_;
  bool ended = false;
  {
    std::unique_lock lock{state.mutex};
    state.stopping = true;
    state.linger = linger;
    state.give_up = Clock::now() + linger;
    state.Wake();
    // The writer's poll() returns by give_up; only a write() it is inside
    // can keep it longer.
    ended = state.writer_ended.wait_until(
        lock, state.give_up + kLauncherOutputWriterGrace,
        [&state] { return state.descriptors_ended; });
    if (!ended) {
      // From here the writer adds nothing to talos.log.
      state.abandoned = true;
      state.NoteUnwritten();
    }
    state.FlushHeldNotes();
    state.file_done = true;
  }
  state.file_wake.notify_all();
  if (descriptor_writer_.joinable()) {
    if (ended) {
      descriptor_writer_.join();
    } else {
      descriptor_writer_.detach();
    }
  }
  if (file_writer_.joinable()) file_writer_.join();
  if (previous_[0] != nullptr) {
    std::cout.rdbuf(previous_[0]);
    std::cerr.rdbuf(previous_[1]);
    std::clog.rdbuf(previous_[2]);
  }
}

void LauncherOutput::State::DescriptorLoop() {
#ifdef _WIN32
  std::string batch[2];
  std::size_t written[2]{0, 0};
  for (;;) {
    bool any = false;
    bool stopped = false;
    bool noted = false;
    Clock::time_point until;
    {
      std::unique_lock lock{mutex};
      for (;;) {
        any = false;
        for (std::size_t i = 0; i < 2; ++i) {
          Descriptor& descriptor = descriptors[i];
          if (descriptor.closed) continue;
          if (written[i] == batch[i].size() &&
              (!descriptor.pending.empty() || descriptor.dropped != 0)) {
            batch[i] = std::move(descriptor.pending);
            descriptor.pending.clear();
            written[i] = 0;
            if (descriptor.dropped != 0) {
              batch[i] += detail::DropNote(batch[i], descriptor.dropped,
                                           std::string{"the launcher's "} +
                                               descriptor.name +
                                               " fell behind");
              if (!file_path.empty() && !abandoned) {
                NoteInFile("[launcher] " + std::to_string(descriptor.dropped) +
                           " bytes for the launcher's " + descriptor.name +
                           " were not written: its reader fell behind\n");
                noted = true;
              }
              descriptor.dropped = 0;
            }
          }
          descriptor.taken = batch[i].size() - written[i];
          if (descriptor.taken != 0) any = true;
        }
        stopped = stopping;
        until = give_up;
        if (any || stopped) break;
        desc_wake.wait(lock);
      }
    }
    if (noted) file_wake.notify_one();
    if (stopped && !any) break;
    if (stopped && Clock::now() >= until) break;
    for (std::size_t i = 0; i < 2; ++i) {
      if (written[i] >= batch[i].size()) continue;
      Descriptor& descriptor = descriptors[i];
      const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(
          batch[i].size() - written[i], std::numeric_limits<DWORD>::max()));
      DWORD wrote = 0;
      if (::WriteFile(descriptor.handle, batch[i].data() + written[i], chunk,
                      &wrote, nullptr) &&
          wrote > 0) {
        written[i] += static_cast<std::size_t>(wrote);
        const std::lock_guard lock{mutex};
        descriptor.taken = batch[i].size() - written[i];
        continue;
      }
      const DWORD win_err = ::GetLastError();
      bool left_behind = false;
      {
        const std::lock_guard lock{mutex};
        descriptor.closed = true;
        descriptor.pending.clear();
        descriptor.dropped = 0;
        descriptor.taken = 0;
        left_behind = abandoned;
      }
      batch[i].clear();
      written[i] = 0;
      if (left_behind) continue;
      const std::string line = std::string{"[launcher] "} + descriptor.name +
                               ": Win32 error " + std::to_string(win_err) +
                               "; the launcher no longer writes to it (its "
                               "lines are in talos.log, node output in each "
                               "<name>.log)\n";
      {
        const std::lock_guard lock{mutex};
        Descriptor& other = descriptors[i == 0 ? target[1] : 0];
        if (!other.closed)
          other.dropped += Append(other.pending, line.data(), line.size());
        NoteInFile(line);
      }
      file_wake.notify_one();
      Wake();
    }
  }
  {
    const std::lock_guard lock{mutex};
    for (std::size_t i = 0; i < 2; ++i)
      descriptors[i].taken = batch[i].size() - written[i];
    if (!abandoned) NoteUnwritten();
    descriptors_ended = true;
  }
  writer_ended.notify_all();
#else
  // What each descriptor's writer has taken, and how much of it is written.
  std::string batch[2];
  std::size_t written[2]{0, 0};
  for (;;) {
    bool any = false;
    bool stopped = false;
    bool noted = false;  // talos.log's buffer got a drop note.
    Clock::time_point until;
    {
      const std::lock_guard lock{mutex};
      for (std::size_t i = 0; i < 2; ++i) {
        Descriptor& descriptor = descriptors[i];
        if (descriptor.closed) continue;
        if (written[i] == batch[i].size() &&
            (!descriptor.pending.empty() || descriptor.dropped != 0)) {
          batch[i] = std::move(descriptor.pending);
          descriptor.pending.clear();
          written[i] = 0;
          if (descriptor.dropped != 0) {
            batch[i] += detail::DropNote(batch[i], descriptor.dropped,
                                         std::string{"the launcher's "} +
                                             descriptor.name + " fell behind");
            // In talos.log too: nobody may ever read the stream's note, and
            // talos.log is what session_report reads. One per drain; none
            // once Stop has left this writer behind.
            if (!file_path.empty() && !abandoned) {
              NoteInFile("[launcher] " + std::to_string(descriptor.dropped) +
                         " bytes for the launcher's " + descriptor.name +
                         " were not written: its reader fell behind\n");
              noted = true;
            }
            descriptor.dropped = 0;
          }
        }
        descriptor.taken = batch[i].size() - written[i];
        if (descriptor.taken != 0) any = true;
      }
      stopped = stopping;
      until = give_up;
    }
    if (noted) file_wake.notify_one();
    if (stopped && !any) break;
    int timeout = -1;
    if (stopped) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                            until - Clock::now())
                            .count();
      if (left <= 0) break;
      timeout = static_cast<int>(left) + 1;
    }
    ::pollfd fds[3]{{wake[0], POLLIN, 0}};
    std::size_t which[3]{};
    nfds_t count = 1;
    for (std::size_t i = 0; i < 2; ++i) {
      if (written[i] >= batch[i].size()) continue;
      which[count] = i;
      fds[count++] = ::pollfd{descriptors[i].fd, POLLOUT, 0};
    }
    const int ready = ::poll(fds, count, timeout);
    if (ready < 0 && errno == EINTR) continue;
    if (ready < 0) {
      // Nothing says which is writable: try each, which may block here.
      for (nfds_t f = 1; f < count; ++f) fds[f].revents = POLLOUT;
    }
    if (fds[0].revents != 0) detail::DrainWakes(wake[0]);
    for (nfds_t f = 1; f < count; ++f) {
      if (fds[f].revents == 0) continue;
      const std::size_t i = which[f];
      Descriptor& descriptor = descriptors[i];
      const std::size_t size =
          std::min(descriptor.chunk, batch[i].size() - written[i]);
      // May block on what the descriptor cannot take at once (a terminal);
      // Stop does not wait for that.
      const ssize_t wrote =
          ::write(descriptor.fd, batch[i].data() + written[i], size);
      if (wrote > 0) {
        written[i] += static_cast<std::size_t>(wrote);
        const std::lock_guard lock{mutex};
        descriptor.taken = batch[i].size() - written[i];
        continue;
      }
      if (wrote < 0 &&
          (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
        continue;
      // A write that cannot succeed later (EPIPE: a reader that closed the
      // pipe, the launcher ignoring SIGPIPE; a broken descriptor): nothing
      // more goes to it this session.
      const int error = wrote < 0 ? errno : EIO;
      bool left_behind = false;
      {
        const std::lock_guard lock{mutex};
        descriptor.closed = true;
        descriptor.pending.clear();
        descriptor.dropped = 0;
        descriptor.taken = 0;
        left_behind = abandoned;
      }
      batch[i].clear();
      written[i] = 0;
      if (left_behind) continue;
      const std::string line = std::string{"[launcher] "} + descriptor.name +
                               ": " + std::strerror(error) +
                               "; the launcher no longer writes to it (its "
                               "lines are in talos.log, node output in each "
                               "<name>.log)\n";
      {
        // On the other stream, and in talos.log once the line in progress
        // there has ended.
        const std::lock_guard lock{mutex};
        Descriptor& other = descriptors[i == 0 ? target[1] : 0];
        if (!other.closed)
          other.dropped += Append(other.pending, line.data(), line.size());
        NoteInFile(line);
      }
      file_wake.notify_one();
      Wake();
    }
  }
  // Stopped: what the descriptors did not take within the linger, unless
  // Stop, no longer waiting, has said so itself.
  {
    const std::lock_guard lock{mutex};
    for (std::size_t i = 0; i < 2; ++i)
      descriptors[i].taken = batch[i].size() - written[i];
    if (!abandoned) NoteUnwritten();
    descriptors_ended = true;
  }
  writer_ended.notify_all();
#endif
}

void LauncherOutput::State::FileLoop() {
  detail::LogFile file;
  std::unique_lock lock{mutex};
  for (;;) {
    file_wake.wait(lock, [this] {
      return !file_pending.empty() || file_dropped != 0 || file_done;
    });
    if (file_pending.empty() && file_dropped == 0) break;  // file_done.
    std::string bytes = std::move(file_pending);
    file_pending.clear();
    if (file_dropped != 0) {
      bytes += detail::DropNote(bytes, file_dropped,
                                "the launcher's log writer fell behind");
      file_dropped = 0;
    }
    const std::string path = file_path;
    lock.unlock();
    detail::WriteLog(file, path, std::move(bytes));
    lock.lock();
  }
  lock.unlock();
  if (file.fd >= 0) {
#ifdef _WIN32
    ::_close(file.fd);
#else
    ::close(file.fd);
#endif
  }
}

}  // namespace talos::launcher
