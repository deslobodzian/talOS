#include "talOS/memory/shm_name.h"

#include <cstdint>
#include <cstdlib>
#include <string>
#include <string_view>

std::string ShmObjectName(std::string_view topic, std::string_view ns) {
  if (topic.starts_with("/~")) return std::string{topic};
  std::string_view stripped = topic;
  while (stripped.starts_with('/')) {
    stripped.remove_prefix(1);
  }
  std::string result;
  result.reserve(stripped.size() + 1);
  result.push_back('/');
  for (const char c : stripped) {
    result.push_back(c == '/' ? '.' : c);
  }
  if (!ns.empty()) {
    constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ULL;
    constexpr std::uint64_t kFnvPrime = 1099511628211ULL;
    constexpr int kTopNibbleShiftBits = 60;
    constexpr int kNibbleBits = 4;
    constexpr std::uint64_t kNibbleMask = 0xf;
    std::uint64_t hash = kFnvOffsetBasis;
    const auto append = [&hash](std::string_view bytes) {
      for (const unsigned char byte : bytes) {
        hash ^= byte;
        hash *= kFnvPrime;
      }
    };
    append(ns);
    append(std::string_view{"\0", 1});
    append(result);
    constexpr char kHex[] = "0123456789abcdef";
    result.assign("/~");
    for (int shift = kTopNibbleShiftBits; shift >= 0; shift -= kNibbleBits) {
      result.push_back(kHex[(hash >> shift) & kNibbleMask]);
    }
  }
  return result;
}

std::string ShmObjectName(std::string_view topic) {
  static const std::string kNamespace = [] {
    if (const char* value = std::getenv("TALOS_SHM_NAMESPACE")) {
      return std::string{value};
    }
    if (const char* value = std::getenv("TEST_TMPDIR")) {
      return std::string{value};
    }
    return std::string{};
  }();
  return ShmObjectName(topic, kNamespace);
}
