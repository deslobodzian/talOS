#pragma once

// Package-private helpers and build state shared across studio/review's
// session translation units (session.cc, session_manifest.cc,
// session_timeline.cc, session_read.cc). Not part of the public header set.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "studio/review/session.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/launcher/hardware_record.h"

namespace studio::review::detail {

inline constexpr std::int64_t kNanosPerSecond = 1'000'000'000;
inline constexpr std::uint16_t kInlineSourceBits = 63;
inline constexpr std::size_t kOverflowWordBits = 64;
inline constexpr std::uint64_t kOverflowFallbackBit = std::uint64_t{1}
                                                      << kInlineSourceBits;

inline constexpr std::uint8_t kSendKindBit = 1u;
inline constexpr std::uint8_t kMessageKindBit = 2u;

inline constexpr std::uintmax_t kMaxManifestBytes = std::uintmax_t{4} << 20;
inline constexpr std::uintmax_t kMaxConfigBytes = std::uintmax_t{1} << 20;
inline constexpr std::int64_t kBridgeStatusSearchNs = 1'000'000'000;

inline std::int64_t FloorSecond(std::int64_t ns) noexcept {
  std::int64_t second = ns / kNanosPerSecond;
  if (ns % kNanosPerSecond < 0) --second;
  return second;
}

inline std::uint64_t SourceBit(std::uint16_t source_id) noexcept {
  return std::uint64_t{1} << std::min<std::uint16_t>(source_id,
                                                     kInlineSourceBits);
}

// A value a reader received: a MESSAGE, or a SEND its transport accepted
// (a failed send is logged too, and reached no reader).
inline bool IsValueRecord(const talos::event::log::RecordHeader& header) {
  return header.kind ==
             static_cast<std::uint16_t>(talos::event::EventKind::MESSAGE) ||
         talos::event::log::IsAcceptedSend(header);
}

inline void SaturatingAdd(std::uint64_t& dst, std::uint64_t add) noexcept {
  constexpr std::uint64_t kMax = std::numeric_limits<std::uint64_t>::max();
  dst = add > kMax - dst ? kMax : dst + add;
}

inline std::int64_t ClampedSubI64(std::int64_t a, std::int64_t b,
                                  std::int64_t min_val) noexcept {
  const __int128 diff = static_cast<__int128>(a) - static_cast<__int128>(b);
  constexpr __int128 kMax = std::numeric_limits<std::int64_t>::max();
  if (diff < static_cast<__int128>(min_val)) return min_val;
  if (diff > kMax) return std::numeric_limits<std::int64_t>::max();
  return static_cast<std::int64_t>(diff);
}

// Single canonical stream tracked during Open(): SEND beats MESSAGE; lowest
// file index wins among SENDs, lexicographically smallest path wins among
// MESSAGEs (matching post-scan topic selection).
struct CanonicalStream {
  std::optional<std::size_t> file;
  bool is_send{false};
};

enum class StreamAction : std::uint8_t {
  kSkip,
  kContinue,
  kReset,
};

StreamAction SelectCanonicalStream(CanonicalStream& stream,
                                   const std::vector<LogFile>& files,
                                   std::size_t file, bool is_send);

struct RawAlertInterval {
  std::int64_t start_ns{0};
  std::int64_t end_ns{0};
};
static_assert(sizeof(RawAlertInterval) == 16,
              "REQ-OPS-42: 16 B per transient alert interval");

struct AlertChannelState {
  bool active{false};
  std::int64_t start_ns{0};
  std::vector<RawAlertInterval> intervals;
  std::uint64_t dropped{0};
};

struct AlertStream {
  std::vector<AlertChannelState> channels;
  std::int64_t last_publish_ns{std::numeric_limits<std::int64_t>::min()};
};

struct ModeStream {
  std::vector<ModeInterval> intervals;
  std::uint64_t dropped{0};
  std::int64_t last_publish_ns{std::numeric_limits<std::int64_t>::min()};
  ModeKind last_mode{ModeKind::kDisabled};
  bool last_fms{false};
  bool closed_last{false};
};

// Timeline extraction helpers (session_timeline.cc).
void IngestModeRecord(CanonicalStream& canon, ModeStream& stream,
                      const std::vector<LogFile>& files, std::size_t file,
                      bool is_send, std::int64_t publish_ns,
                      std::span<const std::byte> payload);

void IngestAlertRecord(CanonicalStream& canon, AlertStream& stream,
                       const std::vector<LogFile>& files, std::size_t file,
                       bool is_send, std::int64_t publish_ns,
                       const std::vector<talos::telemetry::Channel>& channels,
                       const std::vector<std::uint32_t>& alert_channels,
                       std::span<const std::byte> payload);

void FinalizeModes(ModeStream& stream, std::int64_t session_end_ns,
                   std::vector<ModeInterval>& out_modes,
                   std::uint64_t& out_dropped);

void AppendTopicAlerts(AlertStream& stream,
                       const std::vector<std::uint32_t>& alert_channels,
                       std::uint32_t topic_idx, std::int64_t session_end_ns,
                       const std::vector<Topic>& topics,
                       std::vector<AlertInterval>& combined,
                       std::uint64_t& out_dropped);

void SortAlerts(const std::vector<Topic>& topics,
                std::vector<AlertInterval>& alerts);

// Manifest, log discovery, protocol check, and origin clock helpers
// (session_manifest.cc).
std::vector<std::string> SessionLogFiles(const std::filesystem::path& dir);

struct SessionManifestMetadata {
  std::optional<std::uint16_t> hardware_protocol_version;
  std::string config_path;
  // Raw JSON text kept only when valid object JSON was loaded, so runs can be
  // mapped once origin_wall_ns is computed without exposing nlohmann::json in
  // this header.
  std::string raw_json;
};

SessionManifestMetadata LoadSessionManifest(const std::filesystem::path& dir);

talos::launcher::HardwareProtocolCheck BuildHardwareProtocolCheck(
    const std::filesystem::path& dir, const std::vector<std::string>& paths,
    std::optional<std::uint16_t> manifest_protocol_version);

std::int64_t ComputeOriginWallNs(const std::vector<LogFile>& files);

void ApplySessionManifest(const std::filesystem::path& dir,
                          const SessionManifestMetadata& manifest,
                          std::int64_t origin_wall_ns,
                          std::vector<RunInterval>& runs,
                          std::uint64_t& runs_dropped, std::string& pose_topic);

}  // namespace studio::review::detail
