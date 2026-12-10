#include "studio/http/loopback_test_util.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdlib>
#include <memory>
#include <optional>
#include <utility>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "studio/http/scoped_fd.h"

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

std::string ExchangeLoopbackTcp(std::uint16_t port, std::string_view raw,
                                int timeout_s, bool stop_at_content_length) {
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
  if (stderr_fd_ >= 0) {
    ::close(stderr_fd_);
    stderr_fd_ = -1;
  }
}

ScopedServerProcess::ScopedServerProcess(ScopedServerProcess&& other) noexcept
    : pid_(std::exchange(other.pid_, -1)),
      stderr_fd_(std::exchange(other.stderr_fd_, -1)),
      reaped_(std::exchange(other.reaped_, true)),
      exit_status_(other.exit_status_),
      port_(std::exchange(other.port_, 0)),
      listening_line_(std::move(other.listening_line_)),
      stderr_output_(std::move(other.stderr_output_)) {}

ScopedServerProcess& ScopedServerProcess::operator=(
    ScopedServerProcess&& other) noexcept {
  if (this != &other) {
    (void)Stop();
    if (stderr_fd_ >= 0) ::close(stderr_fd_);
    pid_ = std::exchange(other.pid_, -1);
    stderr_fd_ = std::exchange(other.stderr_fd_, -1);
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
  if (stderr_fd_ >= 0) {
    ::close(stderr_fd_);
    stderr_fd_ = -1;
  }
  listening_line_.clear();
  stderr_output_.clear();
  port_ = 0;
  exit_status_ = 0;

  if (options.args.empty()) return false;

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
}

void ScopedServerProcess::DrainStderr() {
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
}

int ScopedServerProcess::Reap() {
  if (reaped_ || pid_ <= 0) return exit_status_;
  int status = 0;
  while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {
  }
  exit_status_ = status;
  reaped_ = true;
  return exit_status_;
}

int ScopedServerProcess::Stop() {
  if (!reaped_ && pid_ > 0) {
    ::kill(pid_, SIGTERM);
  }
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
