#include "studio/http/loopback_test_util.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <array>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdlib>
#include <map>
#include <memory>
#include <optional>
#include <utility>

#include "rules_cc/cc/runfiles/runfiles.h"
#ifndef _WIN32
#include "studio/http/scoped_fd.h"
#endif

namespace studio::http::testing {
namespace {

constexpr int kExecFailedExitCode = 127;
constexpr int kMinTcpPort = 1;
constexpr int kMaxTcpPort = 65535;
constexpr std::size_t kRecvBufBytes = 8192;
constexpr std::size_t kMinStatusLineBytes = 12;  // "HTTP/1.x NNN"
constexpr std::size_t kStatusCodeOffset = 9;
constexpr std::size_t kStatusCodeDigits = 3;
constexpr std::size_t kHeaderTerminatorBytes = 4;  // "\r\n\r\n"

bool ParseListeningPort(std::string_view line, std::uint16_t& port_out) {
  constexpr std::string_view kPrefix = "listening ";
  if (!line.starts_with(kPrefix)) return false;
  std::string_view tail = line.substr(kPrefix.size());
  const std::size_t colon = tail.rfind(':');
  if (colon != std::string_view::npos) {
    tail = tail.substr(colon + 1);
  }
  if (tail.empty()) return false;
  int parsed = 0;
  const auto [end, ec] =
      std::from_chars(tail.data(), tail.data() + tail.size(), parsed);
  if (ec != std::errc{} || end != tail.data() + tail.size() ||
      parsed < kMinTcpPort || parsed > kMaxTcpPort) {
    return false;
  }
  port_out = static_cast<std::uint16_t>(parsed);
  return true;
}

std::optional<std::size_t> ParseContentLength(std::string_view headers) {
  std::size_t pos = 0;
  while (pos < headers.size()) {
    const std::size_t eol = headers.find("\r\n", pos);
    const std::string_view line = eol == std::string_view::npos
                                      ? headers.substr(pos)
                                      : headers.substr(pos, eol - pos);
    const std::size_t colon = line.find(':');
    if (colon != std::string_view::npos) {
      const std::string_view name = line.substr(0, colon);
      constexpr std::string_view kKey = "content-length";
      if (name.size() == kKey.size()) {
        bool match = true;
        for (std::size_t i = 0; i < kKey.size(); ++i) {
          const char c = name[i];
          const char lower =
              (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
          if (lower != kKey[i]) {
            match = false;
            break;
          }
        }
        if (match) {
          std::string_view val = line.substr(colon + 1);
          while (!val.empty() && (val.front() == ' ' || val.front() == '\t')) {
            val.remove_prefix(1);
          }
          while (!val.empty() && (val.back() == ' ' || val.back() == '\t')) {
            val.remove_suffix(1);
          }
          std::size_t length = 0;
          const auto [end, ec] =
              std::from_chars(val.data(), val.data() + val.size(), length);
          if (ec == std::errc{} && end == val.data() + val.size()) {
            return length;
          }
        }
      }
    }
    if (eol == std::string_view::npos) break;
    pos = eol + 2;
  }
  return std::nullopt;
}

#ifdef _WIN32

constexpr DWORD kMsPerSecond = 1000;
constexpr DWORD kStopGraceMs = 2000;

void EnsureWinsock() {
  static const bool initialized = [] {
    WSADATA data{};
    return ::WSAStartup(MAKEWORD(2, 2), &data) == 0;
  }();
  (void)initialized;
}

struct ScopedWinSocket {
  SOCKET sock{INVALID_SOCKET};
  explicit ScopedWinSocket(SOCKET s = INVALID_SOCKET) noexcept : sock(s) {}
  ~ScopedWinSocket() {
    if (sock != INVALID_SOCKET) ::closesocket(sock);
  }
  ScopedWinSocket(const ScopedWinSocket&) = delete;
  ScopedWinSocket& operator=(const ScopedWinSocket&) = delete;
  bool valid() const noexcept { return sock != INVALID_SOCKET; }
};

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

std::wstring BuildCommandLine(const std::vector<std::string>& args) {
  std::wstring cmd;
  for (std::size_t i = 0; i < args.size(); ++i) {
    if (i > 0) cmd.push_back(L' ');
    cmd += QuoteWinArg(args[i]);
  }
  return cmd;
}

std::wstring BuildEnvBlock(
    const std::vector<std::pair<std::string, std::string>>& set_env,
    const std::vector<std::string>& unset_env) {
  auto ci_less = [](const std::wstring& a, const std::wstring& b) {
    return ::_wcsicmp(a.c_str(), b.c_str()) < 0;
  };
  std::map<std::wstring, std::wstring, decltype(ci_less)> env(ci_less);
  LPWCH raw = ::GetEnvironmentStringsW();
  if (raw != nullptr) {
    for (const wchar_t* p = raw; *p != L'\0'; p += std::wcslen(p) + 1) {
      const std::wstring_view entry{p};
      const std::size_t eq = entry.find(L'=');
      if (eq == std::wstring_view::npos || eq == 0) continue;
      env[std::wstring{entry.substr(0, eq)}] =
          std::wstring{entry.substr(eq + 1)};
    }
    ::FreeEnvironmentStringsW(raw);
  }
  for (const std::string& name : unset_env) {
    env.erase(Utf8ToWide(name));
  }
  for (const auto& [name, value] : set_env) {
    env[Utf8ToWide(name)] = Utf8ToWide(value);
  }
  std::wstring block;
  for (const auto& [k, v] : env) {
    block += k;
    block.push_back(L'=');
    block += v;
    block.push_back(L'\0');
  }
  block.push_back(L'\0');
  return block;
}

#endif

std::string ExchangeLoopbackTcp(std::uint16_t port, std::string_view raw,
                                int timeout_s, bool stop_at_content_length) {
#ifdef _WIN32
  EnsureWinsock();
  const ScopedWinSocket fd{::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)};
  if (!fd.valid()) return {};

  const DWORD timeout_ms = static_cast<DWORD>(timeout_s) * kMsPerSecond;
  ::setsockopt(fd.sock, SOL_SOCKET, SO_RCVTIMEO,
               reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
  ::setsockopt(fd.sock, SOL_SOCKET, SO_SNDTIMEO,
               reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd.sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
      0) {
    return {};
  }

  std::size_t sent = 0;
  while (sent < raw.size()) {
    const int n = ::send(fd.sock, raw.data() + sent,
                         static_cast<int>(raw.size() - sent), 0);
    if (n <= 0) return {};
    sent += static_cast<std::size_t>(n);
  }

  std::string response;
  std::array<char, kRecvBufBytes> buf{};
  std::size_t hdr_end = std::string::npos;
  std::size_t expected_length = 0;
  for (;;) {
    const int n =
        ::recv(fd.sock, buf.data(), static_cast<int>(buf.size()), 0);
    if (n <= 0) break;
    response.append(buf.data(), static_cast<std::size_t>(n));
    if (stop_at_content_length) {
      if (hdr_end == std::string::npos) {
        hdr_end = response.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
          expected_length =
              ParseContentLength(std::string_view{response}.substr(0, hdr_end))
                  .value_or(0);
        }
      }
      if (hdr_end != std::string::npos &&
          response.size() >=
              hdr_end + kHeaderTerminatorBytes + expected_length) {
        break;
      }
    }
  }
  return response;
#else
  const ScopedFd fd{::socket(AF_INET, SOCK_STREAM, 0)};
  if (!fd.valid()) return {};

  struct timeval timeout {};
  timeout.tv_sec = timeout_s;
  ::setsockopt(fd.get(), SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  ::setsockopt(fd.get(), SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd.get(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
      0) {
    return {};
  }

  std::size_t sent = 0;
  while (sent < raw.size()) {
    const ssize_t n = ::send(fd.get(), raw.data() + sent, raw.size() - sent, 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return {};
    sent += static_cast<std::size_t>(n);
  }

  std::string response;
  std::array<char, kRecvBufBytes> buf{};
  std::size_t hdr_end = std::string::npos;
  std::size_t expected_length = 0;
  for (;;) {
    const ssize_t n = ::recv(fd.get(), buf.data(), buf.size(), 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    response.append(buf.data(), static_cast<std::size_t>(n));
    if (stop_at_content_length) {
      if (hdr_end == std::string::npos) {
        hdr_end = response.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
          expected_length =
              ParseContentLength(std::string_view{response}.substr(0, hdr_end))
                  .value_or(0);
        }
      }
      if (hdr_end != std::string::npos &&
          response.size() >=
              hdr_end + kHeaderTerminatorBytes + expected_length) {
        break;
      }
    }
  }
  return response;
#endif
}

}  // namespace

std::filesystem::path ResolveTestRunfile(const char* env_var,
                                         const std::string& source_repository) {
  if (env_var == nullptr) return {};
  const std::string repo =
      source_repository.empty() ? BAZEL_CURRENT_REPOSITORY : source_repository;
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(repo, &error));
  if (runfiles == nullptr) return {};
  const char* value = std::getenv(env_var);
  if (value == nullptr) return {};
  return runfiles->Rlocation(value);
}

std::vector<std::pair<std::string, std::string>> TestRunfilesEnvVars(
    const std::string& source_repository) {
  const std::string repo =
      source_repository.empty() ? BAZEL_CURRENT_REPOSITORY : source_repository;
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(repo, &error));
  if (runfiles == nullptr) return {};
  return runfiles->EnvVars();
}

ScopedServerProcess::~ScopedServerProcess() {
  (void)Stop();
#ifdef _WIN32
  if (stderr_handle_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(stderr_handle_));
    stderr_handle_ = nullptr;
  }
  if (process_handle_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(process_handle_));
    process_handle_ = nullptr;
  }
#else
  if (stderr_fd_ >= 0) {
    ::close(stderr_fd_);
    stderr_fd_ = -1;
  }
#endif
}

ScopedServerProcess::ScopedServerProcess(ScopedServerProcess&& other) noexcept
    : pid_(std::exchange(other.pid_, -1)),
#ifdef _WIN32
      process_handle_(std::exchange(other.process_handle_, nullptr)),
      stderr_handle_(std::exchange(other.stderr_handle_, nullptr)),
#else
      stderr_fd_(std::exchange(other.stderr_fd_, -1)),
#endif
      reaped_(std::exchange(other.reaped_, true)),
      exit_status_(other.exit_status_),
      port_(std::exchange(other.port_, 0)),
      listening_line_(std::move(other.listening_line_)),
      stderr_output_(std::move(other.stderr_output_)) {}

ScopedServerProcess& ScopedServerProcess::operator=(
    ScopedServerProcess&& other) noexcept {
  if (this != &other) {
    (void)Stop();
#ifdef _WIN32
    if (stderr_handle_ != nullptr) {
      ::CloseHandle(static_cast<HANDLE>(stderr_handle_));
    }
    if (process_handle_ != nullptr) {
      ::CloseHandle(static_cast<HANDLE>(process_handle_));
    }
    process_handle_ = std::exchange(other.process_handle_, nullptr);
    stderr_handle_ = std::exchange(other.stderr_handle_, nullptr);
#else
    if (stderr_fd_ >= 0) ::close(stderr_fd_);
    stderr_fd_ = std::exchange(other.stderr_fd_, -1);
#endif
    pid_ = std::exchange(other.pid_, -1);
    reaped_ = std::exchange(other.reaped_, true);
    exit_status_ = other.exit_status_;
    port_ = std::exchange(other.port_, 0);
    listening_line_ = std::move(other.listening_line_);
    stderr_output_ = std::move(other.stderr_output_);
  }
  return *this;
}

bool ScopedServerProcess::Start(const ServerProcessOptions& options) {
  (void)Stop();
#ifdef _WIN32
  if (stderr_handle_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(stderr_handle_));
    stderr_handle_ = nullptr;
  }
  if (process_handle_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(process_handle_));
    process_handle_ = nullptr;
  }
#else
  if (stderr_fd_ >= 0) {
    ::close(stderr_fd_);
    stderr_fd_ = -1;
  }
#endif
  listening_line_.clear();
  stderr_output_.clear();
  port_ = 0;
  exit_status_ = 0;

  if (options.args.empty()) return false;

#ifdef _WIN32
  SECURITY_ATTRIBUTES sa{};
  sa.nLength = sizeof(sa);
  sa.bInheritHandle = TRUE;

  HANDLE stdout_rd = nullptr;
  HANDLE stdout_wr = nullptr;
  if (!::CreatePipe(&stdout_rd, &stdout_wr, &sa, 0)) return false;
  ::SetHandleInformation(stdout_rd, HANDLE_FLAG_INHERIT, 0);

  HANDLE stderr_rd = nullptr;
  HANDLE stderr_wr = nullptr;
  if (options.capture_stderr) {
    if (!::CreatePipe(&stderr_rd, &stderr_wr, &sa, 0)) {
      ::CloseHandle(stdout_rd);
      ::CloseHandle(stdout_wr);
      return false;
    }
    ::SetHandleInformation(stderr_rd, HANDLE_FLAG_INHERIT, 0);
  }

  STARTUPINFOW si{};
  si.cb = sizeof(si);
  si.dwFlags = STARTF_USESTDHANDLES;
  si.hStdInput = ::GetStdHandle(STD_INPUT_HANDLE);
  si.hStdOutput = stdout_wr;
  si.hStdError =
      stderr_wr != nullptr ? stderr_wr : ::GetStdHandle(STD_ERROR_HANDLE);

  std::wstring app_name;
  LPCWSTR app_name_ptr = nullptr;
  {
    std::error_code ec;
    std::filesystem::path p{options.args.front()};
    if (!std::filesystem::is_regular_file(p, ec)) {
      std::filesystem::path with_exe{options.args.front() + ".exe"};
      if (std::filesystem::is_regular_file(with_exe, ec)) p = with_exe;
    }
    if (std::filesystem::is_regular_file(p, ec)) {
      app_name = p.make_preferred().wstring();
      app_name_ptr = app_name.c_str();
    }
  }
  std::wstring cmdline = BuildCommandLine(options.args);
  std::wstring env_block;
  LPVOID env_ptr = nullptr;
  DWORD creation_flags = CREATE_NEW_PROCESS_GROUP;
  if (!options.set_env.empty() || !options.unset_env.empty()) {
    env_block = BuildEnvBlock(options.set_env, options.unset_env);
    env_ptr = env_block.data();
    creation_flags |= CREATE_UNICODE_ENVIRONMENT;
  }

  PROCESS_INFORMATION pi{};
  const BOOL ok = ::CreateProcessW(app_name_ptr, cmdline.data(), nullptr,
                                   nullptr, TRUE, creation_flags, env_ptr,
                                   nullptr, &si, &pi);
  ::CloseHandle(stdout_wr);
  if (stderr_wr != nullptr) ::CloseHandle(stderr_wr);
  if (!ok) {
    ::CloseHandle(stdout_rd);
    if (stderr_rd != nullptr) ::CloseHandle(stderr_rd);
    return false;
  }
  ::CloseHandle(pi.hThread);
  pid_ = static_cast<ProcessId>(pi.dwProcessId);
  process_handle_ = pi.hProcess;
  stderr_handle_ = stderr_rd;
  reaped_ = false;

  std::string line;
  char ch = '\0';
  for (;;) {
    DWORD got = 0;
    if (!::ReadFile(stdout_rd, &ch, 1, &got, nullptr) || got == 0) break;
    if (ch == '\n') break;
    if (ch != '\r') line.push_back(ch);
  }
  ::CloseHandle(stdout_rd);

  listening_line_ = std::move(line);
  return ParseListeningPort(listening_line_, port_);
#else
  int stdout_pipe[2]{-1, -1};
  if (::pipe(stdout_pipe) != 0) return false;
  ScopedFd stdout_rd{stdout_pipe[0]};
  ScopedFd stdout_wr{stdout_pipe[1]};

  ScopedFd stderr_rd;
  ScopedFd stderr_wr;
  if (options.capture_stderr) {
    int stderr_pipe[2]{-1, -1};
    if (::pipe(stderr_pipe) != 0) return false;
    stderr_rd.reset(stderr_pipe[0]);
    stderr_wr.reset(stderr_pipe[1]);
  }

  std::vector<char*> argv;
  argv.reserve(options.args.size() + 1);
  for (const std::string& arg : options.args) {
    argv.push_back(const_cast<char*>(arg.c_str()));
  }
  argv.push_back(nullptr);

  const pid_t child = ::fork();
  if (child < 0) return false;
  if (child == 0) {
    for (const std::string& name : options.unset_env) {
      ::unsetenv(name.c_str());
    }
    for (const auto& [name, value] : options.set_env) {
      ::setenv(name.c_str(), value.c_str(), 1);
    }
    ::dup2(stdout_wr.get(), STDOUT_FILENO);
    stdout_rd.reset();
    stdout_wr.reset();
    if (stderr_wr.valid()) {
      ::dup2(stderr_wr.get(), STDERR_FILENO);
      stderr_rd.reset();
      stderr_wr.reset();
    }
    ::execv(argv[0], argv.data());
    ::_exit(kExecFailedExitCode);
  }

  stdout_wr.reset();
  stderr_wr.reset();
  pid_ = child;
  reaped_ = false;
  stderr_fd_ = stderr_rd.release();

  std::string line;
  char ch = '\0';
  for (;;) {
    const ssize_t n = ::read(stdout_rd.get(), &ch, 1);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    if (ch == '\n') break;
    if (ch != '\r') line.push_back(ch);
  }
  stdout_rd.reset();

  listening_line_ = std::move(line);
  return ParseListeningPort(listening_line_, port_);
#endif
}

void ScopedServerProcess::DrainStderr() {
#ifdef _WIN32
  if (stderr_handle_ == nullptr) return;
  std::array<char, kRecvBufBytes> buf{};
  for (;;) {
    DWORD got = 0;
    if (!::ReadFile(static_cast<HANDLE>(stderr_handle_), buf.data(),
                    static_cast<DWORD>(buf.size()), &got, nullptr) ||
        got == 0) {
      break;
    }
    stderr_output_.append(buf.data(), static_cast<std::size_t>(got));
  }
  ::CloseHandle(static_cast<HANDLE>(stderr_handle_));
  stderr_handle_ = nullptr;
#else
  if (stderr_fd_ < 0) return;
  std::array<char, kRecvBufBytes> buf{};
  for (;;) {
    const ssize_t n = ::read(stderr_fd_, buf.data(), buf.size());
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    stderr_output_.append(buf.data(), static_cast<std::size_t>(n));
  }
  ::close(stderr_fd_);
  stderr_fd_ = -1;
#endif
}

int ScopedServerProcess::Reap() {
  if (reaped_ || pid_ <= 0) return exit_status_;
#ifdef _WIN32
  if (process_handle_ != nullptr) {
    ::WaitForSingleObject(static_cast<HANDLE>(process_handle_), INFINITE);
    DWORD code = 0;
    if (::GetExitCodeProcess(static_cast<HANDLE>(process_handle_), &code)) {
      exit_status_ = static_cast<int>(code);
    }
    ::CloseHandle(static_cast<HANDLE>(process_handle_));
    process_handle_ = nullptr;
  }
  reaped_ = true;
  return exit_status_;
#else
  int status = 0;
  while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
  }
  exit_status_ = status;
  reaped_ = true;
  return exit_status_;
#endif
}

int ScopedServerProcess::Stop() {
#ifdef _WIN32
  if (!reaped_ && pid_ > 0 && process_handle_ != nullptr) {
    const std::wstring event_name =
        L"Local\\talos_stop_" + std::to_wstring(pid_);
    HANDLE stop_event =
        ::OpenEventW(EVENT_MODIFY_STATE, FALSE, event_name.c_str());
    if (stop_event != nullptr) {
      ::SetEvent(stop_event);
      ::CloseHandle(stop_event);
    }
    if (::WaitForSingleObject(static_cast<HANDLE>(process_handle_),
                              kStopGraceMs) == WAIT_TIMEOUT) {
      ::TerminateProcess(static_cast<HANDLE>(process_handle_), 1);
    }
  }
#else
  if (!reaped_ && pid_ > 0) {
    ::kill(pid_, SIGTERM);
  }
#endif
  DrainStderr();
  return Reap();
}

int ScopedServerProcess::Wait() {
  DrainStderr();
  return Reap();
}

std::string SendRawLoopbackHttp(std::uint16_t port, std::string_view raw,
                                int timeout_s) {
  return ExchangeLoopbackTcp(port, raw, timeout_s,
                             /*stop_at_content_length=*/false);
}

LoopbackHttpReply SendLoopbackHttp(std::uint16_t port,
                                   const LoopbackHttpRequest& req) {
  const std::string host =
      req.host.empty() ? ("127.0.0.1:" + std::to_string(port)) : req.host;
  std::string wire =
      req.method + " " + req.target + " HTTP/1.1\r\nHost: " + host + "\r\n";
  if (!req.keep_alive) {
    wire += "Connection: close\r\n";
  }
  wire += req.extra_headers;
  if (!req.body.empty()) {
    if (!req.content_type.empty()) {
      wire += "Content-Type: " + req.content_type + "\r\n";
    }
    wire += "Content-Length: " + std::to_string(req.body.size()) + "\r\n";
  }
  wire += "\r\n" + req.body;

  LoopbackHttpReply reply;
  reply.raw = ExchangeLoopbackTcp(port, wire, req.timeout_s, req.keep_alive);
  const std::size_t hdr_end = reply.raw.find("\r\n\r\n");
  if (hdr_end == std::string::npos || reply.raw.size() < kMinStatusLineBytes) {
    return reply;
  }
  if (!std::string_view{reply.raw}.starts_with("HTTP/1.")) {
    return reply;
  }
  int status_code = 0;
  const char* code_begin = reply.raw.data() + kStatusCodeOffset;
  const auto [end, ec] =
      std::from_chars(code_begin, code_begin + kStatusCodeDigits, status_code);
  if (ec != std::errc{} || end != code_begin + kStatusCodeDigits) {
    return reply;
  }
  reply.status = status_code;
  reply.headers = reply.raw.substr(0, hdr_end);
  reply.body = reply.raw.substr(hdr_end + kHeaderTerminatorBytes);
  return reply;
}

}  // namespace studio::http::testing
