#include "talOS/launcher/child_output.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/launcher/child_output_internal.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/spawn.h"
#include "talOS/process/signals_blocked.h"

namespace talos::launcher {
namespace {

// Writes all of `bytes` to `fd`. Returns the bytes left unwritten, with
// errno set, after an error.
std::size_t WriteAll(int fd, std::string_view bytes) {
  while (!bytes.empty()) {
#ifdef _WIN32
    const unsigned int chunk = static_cast<unsigned int>(std::min<std::size_t>(
        bytes.size(), std::numeric_limits<int>::max()));
    const int wrote = ::_write(fd, bytes.data(), chunk);
    if (wrote < 0) return bytes.size();
#else
    const ssize_t wrote = ::write(fd, bytes.data(), bytes.size());
    if (wrote < 0) {
      if (errno == EINTR) continue;
      return bytes.size();
    }
#endif
    bytes.remove_prefix(static_cast<std::size_t>(wrote));
  }
  return 0;
}

#ifndef _WIN32
constexpr std::size_t kWakeDrainBufferBytes = 64;
constexpr mode_t kLogFileMode = 0644;
constexpr std::chrono::milliseconds kPollErrorBackoffMs{10};
#endif

}  // namespace

namespace detail {

std::string DropNote(const std::string& before, uint64_t count,
                     std::string_view why) {
  std::string note = before.empty() || before.back() == '\n' ? "" : "\n";
  return note + "[launcher] " + std::to_string(count) +
         " bytes of output dropped here: " + std::string{why} + "\n";
}

uint64_t WriteLog(LogFile& file, const std::string& path, std::string bytes) {
  if (file.capped) return bytes.size();
  if (file.fd < 0) {
#ifdef _WIN32
    file.fd = ::_open(path.c_str(),
                      _O_WRONLY | _O_CREAT | _O_APPEND | _O_BINARY |
                          _O_NOINHERIT,
                      _S_IREAD | _S_IWRITE);
#else
    file.fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC,
                     kLogFileMode);
#endif
    if (file.fd < 0) {
      if (!file.reported)
        ConsoleLine(std::cerr)
            << "[launcher] cannot open " << path << " (" << std::strerror(errno)
            << "); its output is dropped\n";
      file.reported = true;
      return bytes.size();
    }
  }
  uint64_t lost = 0;
  const std::string cap_note = "\n[launcher] output log reached " +
                               std::to_string(kChildOutputLogMaxBytes) +
                               " bytes; later output is dropped\n";
  if (file.written + bytes.size() > kChildOutputLogMaxBytes) {
    const uint64_t room = kChildOutputLogMaxBytes -
                          std::min<uint64_t>(kChildOutputLogMaxBytes,
                                             file.written + cap_note.size());
    lost = bytes.size() - std::min<uint64_t>(room, bytes.size());
    bytes.resize(bytes.size() - lost);
    bytes += cap_note;
    file.capped = true;
  }
  const std::size_t unwritten = WriteAll(file.fd, bytes);
  file.written += bytes.size() - unwritten;
  if (unwritten != 0 && !file.reported) {
    ConsoleLine(std::cerr) << "[launcher] cannot write " << path << " ("
                           << std::strerror(errno) << "); output is dropped\n";
    file.reported = true;
  }
  return lost + unwritten;
}

#ifndef _WIN32
void WakePipe(int (&fds)[2], const char* what) {
  {
    const std::lock_guard lock{SpawnMutex()};
    if (!CloseOnExecPipe(fds))
      throw std::system_error(errno, std::generic_category(), what);
  }
  for (const int fd : fds)
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
}

void WakeUp(const int (&fds)[2]) {
  if (fds[1] < 0) return;
  const char byte = 0;
  [[maybe_unused]] const ssize_t wrote = ::write(fds[1], &byte, 1);
}

void DrainWakes(int reader) {
  char drained[kWakeDrainBufferBytes];
  while (::read(reader, drained, sizeof drained) > 0) {
  }
}
#else
void WakePipe(int (&fds)[2], const char* /*what*/) {
  fds[0] = -1;
  fds[1] = -1;
}

void WakeUp(const int (& /*fds*/)[2]) {}

void DrainWakes(int /*reader*/) {}
#endif

}  // namespace detail

std::string NodeOutputPath(const std::string& output_dir,
                           std::string_view name) {
  return output_dir + "/" + std::string{name} + ".log";
}

ChildOutput::ChildOutput(LauncherOutput* echo) : echo_{echo} {
#ifdef _WIN32
  try {
    const process::SignalsBlocked blocked;
    writer_ = std::thread{[this] { WriteLoop(); }};
  } catch (...) {
    Stop();
    throw;
  }
#else
  detail::WakePipe(wake_, "child output wake pipe");
  try {
    const process::SignalsBlocked blocked;
    reader_ = std::thread{[this] { ReadLoop(); }};
    writer_ = std::thread{[this] { WriteLoop(); }};
  } catch (...) {
    Stop();
    throw;
  }
#endif
}

ChildOutput::~ChildOutput() { Stop(); }

void ChildOutput::Add(int reader, const std::string& path,
                      std::string_view name, pid_t pid, bool echo,
                      std::string watch_prefix) {
#ifdef _WIN32
  std::shared_ptr<Stream> stream;
  {
    const std::lock_guard lock{mutex_};
    if (stopping_) {
      ::_close(reader);
      return;
    }
    Pending& pending = pending_[path];
    if (!watch_prefix.empty()) {
      pending.watched_pid = pid;
      pending.watched_line.reset();
    }
    const std::string header = "[launcher] " + std::string{name} + " run " +
                               std::to_string(pending.runs++) + ", pid " +
                               std::to_string(pid) + "\n";
    pending.bytes += header;
    dirty_ = true;
    stream = std::make_shared<Stream>(Stream{
        .fd = reader,
        .pid = pid,
        .path = path,
        .echo = echo,
        .header = {},
        .watch_prefix = std::move(watch_prefix),
    });
    ++active_win_readers_;
    win_reader_threads_.emplace_back(
        [this, stream]() mutable { ReadStreamWin(std::move(stream)); });
  }
  arrived_.notify_all();
#else
  ::fcntl(reader, F_SETFL, ::fcntl(reader, F_GETFL) | O_NONBLOCK);
  {
    const std::lock_guard lock{mutex_};
    if (stopping_) {
      ::close(reader);
      return;
    }
    // The reader writes the header once it has drained the previous run's
    // pipe, so that run's last output is not credited to this one.
    Pending& pending = pending_[path];
    if (!watch_prefix.empty()) {
      pending.watched_pid = pid;
      pending.watched_line.reset();
    }
    added_.push_back(Stream{
        .fd = reader,
        .pid = pid,
        .path = path,
        .echo = echo,
        .header = "[launcher] " + std::string{name} + " run " +
                  std::to_string(pending.runs++) + ", pid " +
                  std::to_string(pid) + "\n",
        .watch_prefix = std::move(watch_prefix),
    });
    dirty_ = true;
  }
  arrived_.notify_all();
  Wake();
#endif
}

std::optional<std::string> ChildOutput::MatchedLine(const std::string& path,
                                                    pid_t pid) const {
  const std::lock_guard lock{mutex_};
  const auto found = pending_.find(path);
  if (found == pending_.end() || found->second.watched_pid != pid) {
    return std::nullopt;
  }
  return found->second.watched_line;
}

void ChildOutput::Stop(std::chrono::milliseconds linger) {
#ifdef _WIN32
  std::vector<std::thread> threads_to_join;
  bool all_finished = false;
  {
    std::unique_lock lock{mutex_};
    if (stopping_ && win_reader_threads_.empty() && !writer_.joinable()) return;
    stopping_ = true;
    linger_ = linger;
    all_finished = readers_done_cv_.wait_for(
        lock, linger, [this] { return active_win_readers_ == 0; });
    threads_to_join.swap(win_reader_threads_);
  }
  if (!all_finished) {
    for (auto& t : threads_to_join) {
      if (t.joinable()) {
        ::CancelSynchronousIo(static_cast<HANDLE>(t.native_handle()));
      }
    }
    std::unique_lock lock{mutex_};
    readers_done_cv_.wait_for(lock, std::chrono::milliseconds{100},
                              [this] { return active_win_readers_ == 0; });
  }
  for (auto& t : threads_to_join) {
    if (!t.joinable()) continue;
    if (all_finished) {
      t.join();
    } else {
      t.join();
    }
  }
  {
    const std::lock_guard lock{mutex_};
    reader_done_ = true;
  }
  arrived_.notify_all();
  if (writer_.joinable()) writer_.join();
#else
  {
    const std::lock_guard lock{mutex_};
    if (stopping_ && !reader_.joinable() && !writer_.joinable()) return;
    stopping_ = true;
    linger_ = linger;
  }
  Wake();
  if (reader_.joinable()) reader_.join();
  {
    const std::lock_guard lock{mutex_};
    reader_done_ = true;
  }
  arrived_.notify_all();
  if (writer_.joinable()) writer_.join();
  for (int& fd : wake_) {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }
#endif
}

uint64_t ChildOutput::Dropped(const std::string& path) const {
  const std::lock_guard lock{mutex_};
  const auto found = pending_.find(path);
  return found == pending_.end() ? 0 : found->second.dropped_total;
}

void ChildOutput::Wake() { detail::WakeUp(wake_); }

std::optional<std::string> ChildOutput::ScanWatchedLine(
    Stream& stream, std::string_view bytes) {
  while (!bytes.empty() && !stream.watch_matched) {
    if (stream.watch_discard) {
      const std::size_t nl = bytes.find('\n');
      if (nl == std::string_view::npos) return std::nullopt;
      bytes.remove_prefix(nl + 1);
      stream.watch_discard = false;
      continue;
    }
    const std::size_t nl = bytes.find('\n');
    if (nl == std::string_view::npos) {
      if (stream.watch_held.size() + bytes.size() >
          kChildOutputWatchLineBytes) {
        stream.watch_held.clear();
        stream.watch_discard = true;
      } else {
        stream.watch_held.append(bytes);
      }
      return std::nullopt;
    }
    const std::string_view part = bytes.substr(0, nl);
    bytes.remove_prefix(nl + 1);
    if (stream.watch_held.size() + part.size() > kChildOutputWatchLineBytes) {
      stream.watch_held.clear();
      continue;
    }
    stream.watch_held.append(part);
    if (!stream.watch_held.empty() && stream.watch_held.back() == '\r') {
      stream.watch_held.pop_back();
    }
    if (stream.watch_held.starts_with(stream.watch_prefix)) {
      stream.watch_matched = true;
      std::string matched = std::move(stream.watch_held);
      stream.watch_held.clear();
      return matched;
    }
    stream.watch_held.clear();
  }
  return std::nullopt;
}

void ChildOutput::Deliver(Stream& stream, const char* data, std::size_t size) {
  std::optional<std::string> matched;
  if (!stream.watch_prefix.empty() && !stream.watch_matched) {
    matched = ScanWatchedLine(stream, std::string_view{data, size});
  }
  bool woke_watch = false;
  {
    const std::lock_guard lock{mutex_};
    Pending& pending = pending_[stream.path];
    const std::size_t room =
        kChildOutputBufferBytes -
        std::min(kChildOutputBufferBytes, pending.bytes.size());
    const std::size_t kept = std::min(size, room);
    pending.bytes.append(data, kept);
    pending.dropped += size - kept;
    pending.dropped_total += size - kept;
    if (matched && pending.watched_pid == stream.pid && !pending.watched_line) {
      pending.watched_line = std::move(*matched);
      woke_watch = true;
    }
    dirty_ = true;
  }
  arrived_.notify_all();
  if (woke_watch) SupervisionWakeup::Wake();
  if (!stream.echo || echo_ == nullptr) return;
  // Whole lines only, so that nothing lands inside one on the console.
  const std::string_view bytes{data, size};
  const std::size_t last = bytes.rfind('\n');
  if (last != std::string_view::npos) {
    if (stream.echo_held.empty()) {
      echo_->Echo(bytes.substr(0, last + 1));
    } else {
      stream.echo_held.append(bytes.substr(0, last + 1));
      echo_->Echo(stream.echo_held);
      stream.echo_held.clear();
    }
  }
  stream.echo_held.append(
      last == std::string_view::npos ? bytes : bytes.substr(last + 1));
  // A line that never ends would hold memory without bound: forward it,
  // split, as a line of its own.
  if (stream.echo_held.size() > kChildOutputReadBytes) EndEcho(stream);
}

void ChildOutput::EndEcho(Stream& stream) {
  if (stream.echo_held.empty()) return;
  // A line of its own on the console, so that the next line (the launcher's
  // "exited", which can come first) does not join it. Only the echo: the
  // log has every byte as it was read.
  stream.echo_held += '\n';
  if (echo_ != nullptr) echo_->Echo(stream.echo_held);
  stream.echo_held.clear();
}

#ifdef _WIN32
void ChildOutput::ReadStreamWin(std::shared_ptr<Stream> stream) {
  std::vector<char> buffer(kChildOutputReadBytes);
  const intptr_t raw = ::_get_osfhandle(stream->fd);
  if (raw != -1) {
    HANDLE handle = reinterpret_cast<HANDLE>(raw);
    for (;;) {
      DWORD got = 0;
      if (!::ReadFile(handle, buffer.data(),
                      static_cast<DWORD>(buffer.size()), &got, nullptr) ||
          got == 0) {
        break;
      }
      Deliver(*stream, buffer.data(), static_cast<std::size_t>(got));
    }
  }
  EndEcho(*stream);
  ::_close(stream->fd);
  stream->fd = -1;
  {
    const std::lock_guard lock{mutex_};
    if (active_win_readers_ > 0) --active_win_readers_;
  }
  readers_done_cv_.notify_all();
}

void ChildOutput::ReadLoop() {}
#else
void ChildOutput::ReadLoop() {
  std::vector<Stream> streams;
  std::vector<Stream> picked;
  std::vector<::pollfd> fds;
  std::vector<char> buffer(kChildOutputReadBytes);
  std::optional<Clock::time_point> give_up;
  for (;;) {
    {
      const std::lock_guard lock{mutex_};
      picked.swap(added_);
      if (stopping_ && !give_up) give_up = Clock::now() + linger_;
    }
    for (auto& stream : picked) {
      // An earlier run's pipe for the same log may still hold its last
      // output (a restart can follow the exit at once): read what it holds
      // before this run's header. Its descendants may keep it open.
      for (auto& earlier : streams) {
        if (earlier.fd < 0 || earlier.path != stream.path) continue;
        for (;;) {
          const ssize_t got = ::read(earlier.fd, buffer.data(), buffer.size());
          if (got > 0) {
            Deliver(earlier, buffer.data(), static_cast<std::size_t>(got));
          } else if (got < 0 && errno == EINTR) {
            continue;
          } else {
            if (got == 0 || errno != EAGAIN) {
              EndEcho(earlier);
              ::close(earlier.fd);
              earlier.fd = -1;
            }
            break;
          }
        }
      }
      {
        const std::lock_guard lock{mutex_};
        pending_[stream.path].bytes += stream.header;
        dirty_ = true;
      }
      arrived_.notify_all();
      stream.header.clear();
      streams.push_back(std::move(stream));
    }
    picked.clear();
    std::erase_if(streams, [](const Stream& stream) { return stream.fd < 0; });
    if (give_up && (streams.empty() || Clock::now() >= *give_up)) break;
    fds.assign(1, ::pollfd{wake_[0], POLLIN, 0});
    for (const auto& stream : streams)
      fds.push_back(::pollfd{stream.fd, POLLIN, 0});
    int timeout = -1;
    if (give_up) {
      timeout = static_cast<int>(std::max<int64_t>(
          0, std::chrono::duration_cast<std::chrono::milliseconds>(*give_up -
                                                                   Clock::now())
                     .count() +
                 1));
    }
    if (::poll(fds.data(), fds.size(), timeout) < 0) {
      // Never give the pipes up while their children may still write.
      if (errno != EINTR) std::this_thread::sleep_for(kPollErrorBackoffMs);
      continue;
    }
    if (fds[0].revents != 0) detail::DrainWakes(wake_[0]);
    std::size_t kept = 0;
    for (std::size_t i = 0; i < streams.size(); ++i) {
      bool open = true;
      if (fds[i + 1].revents != 0) {
        const ssize_t got = ::read(streams[i].fd, buffer.data(), buffer.size());
        if (got > 0) {
          Deliver(streams[i], buffer.data(), static_cast<std::size_t>(got));
        } else if (got == 0 || (errno != EINTR && errno != EAGAIN)) {
          open = false;
        }
      }
      if (open) {
        // Never a self-move, which may empty the path.
        if (kept != i) streams[kept] = std::move(streams[i]);
        ++kept;
      } else {
        EndEcho(streams[i]);
        ::close(streams[i].fd);
      }
    }
    streams.resize(kept);
  }
  // The session's end: what a member left of a line is shown, as a line.
  for (auto& stream : streams) {
    EndEcho(stream);
    ::close(stream.fd);
  }
}
#endif

void ChildOutput::WriteLoop() {
  std::map<std::string, detail::LogFile> files;
  std::unique_lock lock{mutex_};
  for (;;) {
    arrived_.wait(lock, [this] { return dirty_ || reader_done_; });
    if (!dirty_ && reader_done_) break;
    dirty_ = false;
    std::vector<std::pair<std::string, std::string>> batches;
    for (auto& [path, pending] : pending_) {
      if (pending.bytes.empty() && pending.dropped == 0) continue;
      std::string bytes = std::move(pending.bytes);
      pending.bytes.clear();
      if (pending.dropped != 0) {
        bytes += detail::DropNote(bytes, pending.dropped,
                                  "the launcher's log writer fell behind");
        pending.dropped = 0;
      }
      batches.emplace_back(path, std::move(bytes));
    }
    lock.unlock();
    std::vector<std::pair<std::string, uint64_t>> lost;
    for (auto& [path, bytes] : batches) {
      const uint64_t count =
          detail::WriteLog(files[path], path, std::move(bytes));
      if (count != 0) lost.emplace_back(path, count);
    }
    lock.lock();
    for (const auto& [path, count] : lost)
      pending_[path].dropped_total += count;
  }
  lock.unlock();
  for (auto& [path, file] : files) {
    if (file.fd >= 0) {
#ifdef _WIN32
      ::_close(file.fd);
#else
      ::close(file.fd);
#endif
    }
  }
}

pid_t SpawnDrained(std::vector<std::string> args, std::string& error,
                   ChildOutput& output, const std::string& path,
                   std::string_view name, bool echo, bool hold_stop,
                   std::string watch_prefix) {
  int reader = -1;
  const pid_t pid = SpawnProcess(std::move(args), error, SpawnOutput::kPipe,
                                 &reader, nullptr, hold_stop);
  if (pid > 0) {
    output.Add(reader, path, name, pid, echo, std::move(watch_prefix));
  }
  return pid;
}

}  // namespace talos::launcher
