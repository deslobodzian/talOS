#include "talOS/configuration/cli_flags.h"

#include <charconv>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

namespace talos::config {

uint16_t ParsePortFlag(std::string_view flag, std::string_view value,
                       bool allow_zero) {
  constexpr int kMaxUdpPort = 65535;
  const int min_port = allow_zero ? 0 : 1;
  int port = 0;
  const auto* end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, port);
  if (value.empty() || value.front() == '-' || ec != std::errc{} ||
      ptr != end || port < min_port || port > kMaxUdpPort) {
    throw std::invalid_argument(std::string(flag) + " must be a port in [" +
                                std::to_string(min_port) + ", 65535], not '" +
                                std::string(value) + "'");
  }
  return static_cast<uint16_t>(port);
}

int ParseIntFlag(std::string_view flag, std::string_view value, int min_value) {
  int parsed = 0;
  const char* const end = value.data() + value.size();
  const bool negative_forbidden =
      min_value >= 0 && !value.empty() && value.front() == '-';
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || negative_forbidden || ec != std::errc{} || ptr != end ||
      parsed < min_value) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

uint64_t ParseUint64Flag(std::string_view flag, std::string_view value) {
  uint64_t parsed = 0;
  const char* const end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || ec != std::errc{} || ptr != end) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

}  // namespace talos::config
