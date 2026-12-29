#ifdef _WIN32

#include "talOS/launcher/spawn.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <fcntl.h>
#include <io.h>
#include <windows.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/process/process.h"

namespace talos::launcher {
namespace {

constexpr DWORD kWinSignalExitBase = 0xC0009000u;
constexpr int kWinStatusSignalMask = 0x7F;
constexpr int kWinStatusExitShift = 8;
constexpr int kWinStatusExitMask = 0xFF;

struct WinChildProcess {
  HANDLE process_handle{nullptr};
  HANDLE job_handle{nullptr};
  HANDLE stop_event_handle{nullptr};
  HANDLE wait_handle{nullptr};
  int killed_signal{0};
};

std::map<pid_t, WinChildProcess>& WinChildren() {
  static std::map<pid_t, WinChildProcess> children;
  return children;
}

std::wstring Utf8ToWide(std::string_view text) {
  if (text.empty()) return {};
  const int needed = ::MultiByteToWideChar(
      CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
  if (needed <= 0) return {};
  std::wstring out(static_cast<std::size_t>(needed), L'\0');
  ::MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
                        out.data(), needed);
  return out;
}

std::wstring QuoteWinArg(std::string_view arg) {
  const std::wstring w = Utf8ToWide(arg);
  if (!w.empty() && w.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
    return w;
  }
  std::wstring out;
  out.push_back(L'"');
  for (std::size_t i = 0; i < w.size(); ++i) {
    std::size_t backslashes = 0;
    while (i < w.size() && w[i] == L'\\') {
      ++backslashes;
      ++i;
    }
    if (i == w.size()) {
      out.append(backslashes * 2, L'\\');
      break;
    }
    if (w[i] == L'"') {
      out.append(backslashes * 2 + 1, L'\\');
      out.push_back(L'"');
    } else {
      out.append(backslashes, L'\\');
      out.push_back(w[i]);
    }
  }
  out.push_back(L'"');
  return out;
}

bool HasBatchExtension(std::string_view program) {
  if (program.size() < 4) return false;
  std::string tail{program.substr(program.size() - 4)};
  for (char& c : tail) {
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
  }
  return tail == ".bat" || tail == ".cmd";
}

std::wstring BuildCommandLine(const std::vector<std::string>& args) {
  std::wstring cmd;
  if (!args.empty() && HasBatchExtension(args.front())) {
    cmd = L"cmd.exe /d /c ";
  }
  for (std::size_t i = 0; i < args.size(); ++i) {
    if (i > 0) cmd.push_back(L' ');
    cmd += QuoteWinArg(args[i]);
  }
  return cmd;
}

int WinErrorToErrno(DWORD err) noexcept {
  switch (err) {
    case ERROR_FILE_NOT_FOUND:
    case ERROR_PATH_NOT_FOUND:
      return ENOENT;
    case ERROR_ACCESS_DENIED:
      return EACCES;
    case ERROR_NOT_ENOUGH_MEMORY:
    case ERROR_OUTOFMEMORY:
      return ENOMEM;
    case ERROR_INVALID_PARAMETER:
      return EINVAL;
    default:
      return EIO;
  }
}

void CALLBACK OnWinChildExit(PVOID /*param*/, BOOLEAN /*timed_out*/) {
  SupervisionWakeup::Wake();
}

}  // namespace

std::mutex& SpawnMutex() {
  static std::mutex mutex;
  return mutex;
}

void SignalProcessGroup(pid_t pid, int signal) {
  if (pid <= 0) return;
  HANDLE job = nullptr;
  HANDLE stop_event = nullptr;
  {
    const std::lock_guard lock{SpawnMutex()};
    auto& children = WinChildren();
    const auto found = children.find(pid);
    if (found != children.end()) {
      if (signal == SIGKILL) {
        found->second.killed_signal = SIGKILL;
        job = found->second.job_handle;
      } else {
        stop_event = found->second.stop_event_handle;
      }
    }
  }
  if (signal == SIGKILL) {
    if (job != nullptr) {
      ::TerminateJobObject(job,
                           kWinSignalExitBase + static_cast<DWORD>(SIGKILL));
    } else {
      HANDLE proc =
          ::OpenProcess(PROCESS_TERMINATE, FALSE, static_cast<DWORD>(pid));
      if (proc != nullptr) {
        ::TerminateProcess(proc,
                           kWinSignalExitBase + static_cast<DWORD>(SIGKILL));
        ::CloseHandle(proc);
      }
    }
    return;
  }
  if (stop_event != nullptr) {
    ::SetEvent(stop_event);
    return;
  }
  const std::wstring name =
      Utf8ToWide(process::StopEventName(static_cast<std::uint64_t>(pid)));
  HANDLE opened = ::OpenEventW(EVENT_MODIFY_STATE, FALSE, name.c_str());
  if (opened != nullptr) {
    ::SetEvent(opened);
    ::CloseHandle(opened);
  }
}

void FinishProcessGroup(pid_t pid) {
  if (pid <= 0) return;
  WinChildProcess entry;
  bool found_entry = false;
  {
    const std::lock_guard lock{SpawnMutex()};
    auto& children = WinChildren();
    const auto found = children.find(pid);
    if (found != children.end()) {
      entry = found->second;
      children.erase(found);
      found_entry = true;
    }
  }
  if (!found_entry) return;
  if (entry.job_handle != nullptr) {
    ::TerminateJobObject(entry.job_handle,
                         kWinSignalExitBase + static_cast<DWORD>(SIGKILL));
  }
  if (entry.wait_handle != nullptr) {
    ::UnregisterWaitEx(entry.wait_handle, nullptr);
  }
  if (entry.process_handle != nullptr) ::CloseHandle(entry.process_handle);
  if (entry.stop_event_handle != nullptr) {
    ::CloseHandle(entry.stop_event_handle);
  }
  if (entry.job_handle != nullptr) ::CloseHandle(entry.job_handle);
}

bool CloseOnExecPipe(int (&fds)[2]) {
  if (::_pipe(fds, kChildOutputPipeBytes, _O_BINARY | _O_NOINHERIT) != 0) {
    fds[0] = -1;
    fds[1] = -1;
    return false;
  }
  return true;
}

bool IsTransientSpawnFailure(const SpawnFailure& failure) {
  return (failure.step == kForkStep || failure.step == kGuardianForkStep) &&
         (failure.code == EAGAIN || failure.code == ENOMEM);
}

bool EnterOwnProcessGroup(ChildReport& report) {
  report = ChildReport{};
  report.step = ChildStep::kProcessGroup;
  return true;
}

std::string DescribeProcessGroupRefusal(const ChildReport& /*report*/,
                                        int /*launcher_code*/) {
  return {};
}

std::optional<ChildReport> ReadChildReports(int /*errors*/,
                                            const std::string& /*program*/,
                                            pid_t /*pid*/,
                                            int /*launcher_code*/,
                                            std::ostream& /*notes*/) {
  return std::nullopt;
}

pid_t SpawnProcess(std::vector<std::string> args, std::string& error,
                   SpawnOutput output, int* reader, SpawnFailure* failure,
                   bool /*hold_stop*/) {
  const auto fail = [&error, failure](std::string_view step, int code) {
    error = std::string{step} + ": " + std::strerror(code);
    if (failure != nullptr) *failure = {std::string{step}, code};
    return pid_t{-1};
  };
  if (args.empty() || args.front().empty()) {
    return fail("CreateProcessW", EINVAL);
  }
  if (output != SpawnOutput::kInherit && reader == nullptr) {
    return fail("output pipe", EINVAL);
  }

  HANDLE job = ::CreateJobObjectW(nullptr, nullptr);
  if (job == nullptr) {
    return fail("CreateJobObjectW", WinErrorToErrno(::GetLastError()));
  }
  JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
  limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
  if (!::SetInformationJobObject(job, JobObjectExtendedLimitInformation,
                                 &limits, sizeof(limits))) {
    const int code = WinErrorToErrno(::GetLastError());
    ::CloseHandle(job);
    return fail("SetInformationJobObject", code);
  }

  std::string program = args.front();
  std::wstring app_name;
  LPCWSTR app_name_ptr = nullptr;
  if (!HasBatchExtension(program)) {
    std::error_code ec;
    std::filesystem::path p{program};
    if (!std::filesystem::is_regular_file(p, ec)) {
      std::filesystem::path with_exe{program + ".exe"};
      if (std::filesystem::is_regular_file(with_exe, ec)) {
        p = std::move(with_exe);
        program = p.string();
      }
    }
    if (std::filesystem::is_regular_file(p, ec)) {
      // Passing lpApplicationName explicitly lets CreateProcessW execute
      // extensionless PE binaries (such as talos_node outputs) without
      // implicitly appending ".exe".
      app_name = p.make_preferred().wstring();
      app_name_ptr = app_name.c_str();
    }
  }
  std::vector<std::string> launch_args = args;
  launch_args.front() = program;
  std::wstring cmdline = BuildCommandLine(launch_args);
  HANDLE pipe_read = nullptr;
  HANDLE pipe_write = nullptr;
  PROCESS_INFORMATION pi{};
  DWORD create_err = 0;
  bool created = false;
  {
    const std::lock_guard spawning{SpawnMutex()};
    if (output != SpawnOutput::kInherit) {
      SECURITY_ATTRIBUTES sa{};
      sa.nLength = sizeof(sa);
      sa.bInheritHandle = TRUE;
      if (!::CreatePipe(&pipe_read, &pipe_write, &sa,
                        static_cast<DWORD>(kChildOutputPipeBytes))) {
        const int code = WinErrorToErrno(::GetLastError());
        ::CloseHandle(job);
        return fail("CreatePipe", code);
      }
      ::SetHandleInformation(pipe_read, HANDLE_FLAG_INHERIT, 0);
    }

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    BOOL inherit = FALSE;
    if (output != SpawnOutput::kInherit) {
      si.dwFlags = STARTF_USESTDHANDLES;
      si.hStdInput = ::GetStdHandle(STD_INPUT_HANDLE);
      si.hStdOutput = pipe_write;
      si.hStdError = output == SpawnOutput::kPipe
                         ? pipe_write
                         : ::GetStdHandle(STD_ERROR_HANDLE);
      inherit = TRUE;
    }

    created =
        ::CreateProcessW(app_name_ptr, cmdline.data(), nullptr, nullptr,
                         inherit, CREATE_SUSPENDED | CREATE_NEW_PROCESS_GROUP,
                         nullptr, nullptr, &si, &pi) != 0;
    if (!created) create_err = ::GetLastError();
    if (pipe_write != nullptr) ::CloseHandle(pipe_write);
    pipe_write = nullptr;
  }

  if (!created) {
    if (pipe_read != nullptr) ::CloseHandle(pipe_read);
    ::CloseHandle(job);
    return fail("CreateProcessW " + args.front(), WinErrorToErrno(create_err));
  }

  const pid_t pid = static_cast<pid_t>(pi.dwProcessId);
  const std::wstring stop_name =
      Utf8ToWide(process::StopEventName(static_cast<std::uint64_t>(pid)));
  HANDLE stop_event = ::CreateEventW(nullptr, TRUE, FALSE, stop_name.c_str());

  if (!::AssignProcessToJobObject(job, pi.hProcess)) {
    ::CloseHandle(job);
    job = nullptr;
  }

  int reader_fd = -1;
  if (pipe_read != nullptr) {
    reader_fd = ::_open_osfhandle(reinterpret_cast<intptr_t>(pipe_read),
                                  _O_RDONLY | _O_BINARY);
    if (reader_fd < 0) {
      const int code = errno;
      ::CloseHandle(pipe_read);
      ::TerminateProcess(pi.hProcess, 1);
      ::CloseHandle(pi.hThread);
      ::CloseHandle(pi.hProcess);
      if (stop_event != nullptr) ::CloseHandle(stop_event);
      if (job != nullptr) ::CloseHandle(job);
      return fail("_open_osfhandle", code);
    }
  }

  HANDLE wait_handle = nullptr;
  ::RegisterWaitForSingleObject(&wait_handle, pi.hProcess, &OnWinChildExit,
                                nullptr, INFINITE, WT_EXECUTEONLYONCE);

  {
    const std::lock_guard lock{SpawnMutex()};
    WinChildren()[pid] = WinChildProcess{
        .process_handle = pi.hProcess,
        .job_handle = job,
        .stop_event_handle = stop_event,
        .wait_handle = wait_handle,
        .killed_signal = 0,
    };
  }

  ::ResumeThread(pi.hThread);
  ::CloseHandle(pi.hThread);

  if (reader != nullptr) *reader = reader_fd;
  return pid;
}

pid_t WaitProcess(pid_t pid, int* status, bool no_hang) {
  if (pid <= 0) {
    errno = ECHILD;
    return -1;
  }
  HANDLE proc = nullptr;
  {
    const std::lock_guard lock{SpawnMutex()};
    auto& children = WinChildren();
    const auto found = children.find(pid);
    if (found == children.end() || found->second.process_handle == nullptr) {
      errno = ECHILD;
      return -1;
    }
    proc = found->second.process_handle;
  }
  const DWORD wait_rc = ::WaitForSingleObject(proc, no_hang ? 0 : INFINITE);
  if (wait_rc == WAIT_TIMEOUT) return 0;
  if (wait_rc != WAIT_OBJECT_0) {
    errno = ECHILD;
    return -1;
  }
  DWORD win_code = 0;
  ::GetExitCodeProcess(proc, &win_code);
  int killed_signal = 0;
  HANDLE wait_handle = nullptr;
  {
    const std::lock_guard lock{SpawnMutex()};
    auto& children = WinChildren();
    const auto found = children.find(pid);
    if (found != children.end()) {
      killed_signal = found->second.killed_signal;
      wait_handle = std::exchange(found->second.wait_handle, nullptr);
      ::CloseHandle(std::exchange(found->second.process_handle, nullptr));
    }
  }
  if (wait_handle != nullptr) {
    ::UnregisterWaitEx(wait_handle, nullptr);
  }
  if (status != nullptr) {
    if (killed_signal != 0 &&
        win_code == kWinSignalExitBase + static_cast<DWORD>(killed_signal)) {
      *status = killed_signal & kWinStatusSignalMask;
    } else {
      *status = static_cast<int>(win_code & kWinStatusExitMask)
                << kWinStatusExitShift;
    }
  }
  return pid;
}

bool ProcessExitedNormally(int status) noexcept {
  return (status & kWinStatusSignalMask) == 0;
}

int ProcessExitCode(int status) noexcept {
  return (status >> kWinStatusExitShift) & kWinStatusExitMask;
}

bool ProcessSignaled(int status) noexcept {
  return (status & kWinStatusSignalMask) != 0;
}

int ProcessTermSignal(int status) noexcept {
  return status & kWinStatusSignalMask;
}

std::string SignalText(int signal) {
  struct Named {
    int signal;
    const char* name;
  };
  static constexpr Named kNames[] = {
      {SIGHUP, "SIGHUP"},   {SIGINT, "SIGINT"},   {SIGILL, "SIGILL"},
      {SIGABRT, "SIGABRT"}, {SIGFPE, "SIGFPE"},   {SIGKILL, "SIGKILL"},
      {SIGSEGV, "SIGSEGV"}, {SIGTERM, "SIGTERM"},
  };
  std::string text = std::to_string(signal);
  for (const auto& named : kNames) {
    if (named.signal == signal) return text + " " + named.name;
  }
  return text;
}

std::string ExitReason(int status) {
  if (ProcessSignaled(status)) {
    return "signal " + SignalText(ProcessTermSignal(status));
  }
  return "exit code " + std::to_string(ProcessExitedNormally(status)
                                           ? ProcessExitCode(status)
                                           : -1);
}

SupervisionWakeup::SupervisionWakeup() {
  const std::lock_guard lock{SpawnMutex()};
  if (wake_event_.load() == nullptr) {
    HANDLE ev = ::CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (ev != nullptr) wake_event_.store(ev);
  }
  installed_ = wake_event_.load() != nullptr;
}

SupervisionWakeup::~SupervisionWakeup() = default;

bool SupervisionWakeup::Wait(std::chrono::nanoseconds timeout) const {
  using std::chrono::milliseconds;
  using std::chrono::nanoseconds;
  if (!installed_) {
    std::this_thread::sleep_for(
        std::clamp(timeout, nanoseconds::zero(), nanoseconds{kUnwokenWait}));
    return false;
  }
  DWORD wait_ms = INFINITE;
  if (timeout != nanoseconds::max()) {
    const auto rounded =
        std::chrono::ceil<milliseconds>(std::max(timeout, nanoseconds::zero()))
            .count();
    wait_ms = static_cast<DWORD>(
        std::min<int64_t>(rounded, std::numeric_limits<DWORD>::max() - 1));
  }
  HANDLE handles[2]{static_cast<HANDLE>(wake_event_.load()), nullptr};
  DWORD count = 1;
  const std::wstring self_stop = Utf8ToWide(process::StopEventName(
      static_cast<std::uint64_t>(::GetCurrentProcessId())));
  HANDLE stop_ev = ::OpenEventW(SYNCHRONIZE, FALSE, self_stop.c_str());
  if (stop_ev != nullptr) {
    handles[count++] = stop_ev;
  }
  const DWORD rc = ::WaitForMultipleObjects(count, handles, FALSE, wait_ms);
  if (stop_ev != nullptr) ::CloseHandle(stop_ev);
  return rc >= WAIT_OBJECT_0 && rc < WAIT_OBJECT_0 + count;
}

void SupervisionWakeup::Wake() {
  HANDLE ev = static_cast<HANDLE>(wake_event_.load());
  if (ev != nullptr) ::SetEvent(ev);
}

}  // namespace talos::launcher

#endif  // _WIN32
