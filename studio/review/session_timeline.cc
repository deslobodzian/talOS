#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "studio/review/session.h"
#include "studio/review/session_internal.h"
#include "talOS/telemetry/channels.h"

namespace studio::review {

std::string_view ModeKindName(ModeKind mode) {
  switch (mode) {
    case ModeKind::kDisabled:
      return "disabled";
    case ModeKind::kTeleop:
      return "teleop";
    case ModeKind::kAuto:
      return "auto";
    case ModeKind::kTest:
      return "test";
    case ModeKind::kEstop:
      return "estop";
  }
  return "disabled";
}

namespace detail {
namespace {

// Channel positions in talos::telemetry::DriverStationChannels().
constexpr std::size_t kDsConnectedIdx = 0;
constexpr std::size_t kDsEnabledIdx = 1;
constexpr std::size_t kDsAutonomousIdx = 2;
constexpr std::size_t kDsTeleopIdx = 3;
constexpr std::size_t kDsTestIdx = 4;
constexpr std::size_t kDsEstopIdx = 5;
constexpr std::size_t kDsFmsAttachedIdx = 6;

ModeKind ModeFromDriverStation(
    const std::array<std::uint64_t,
                     talos::telemetry::kDriverStationChannelCount>& raw) {
  if (raw[kDsEstopIdx] != 0) return ModeKind::kEstop;
  if (raw[kDsConnectedIdx] == 0 || raw[kDsEnabledIdx] == 0) {
    return ModeKind::kDisabled;
  }
  if (raw[kDsAutonomousIdx] != 0) return ModeKind::kAuto;
  if (raw[kDsTeleopIdx] != 0) return ModeKind::kTeleop;
  if (raw[kDsTestIdx] != 0) return ModeKind::kTest;
  return ModeKind::kDisabled;
}

}  // namespace

StreamAction SelectCanonicalStream(CanonicalStream& stream,
                                   const std::vector<LogFile>& files,
                                   std::size_t file, bool is_send) {
  const LogFile& log_file = files[file];
  if (!stream.file.has_value()) {
    stream.file = file;
    stream.is_send = is_send;
    return StreamAction::kReset;
  }
  const std::size_t cur_file = *stream.file;
  const LogFile& cur = files[cur_file];
  if (stream.is_send) {
    if (!is_send) return StreamAction::kSkip;
    if (log_file.process == cur.process) {
      if (file < cur_file) stream.file = file;
      return StreamAction::kContinue;
    }
    if (file < cur_file) {
      stream.file = file;
      return StreamAction::kReset;
    }
    return StreamAction::kSkip;
  }
  if (is_send) {
    stream.file = file;
    stream.is_send = true;
    return StreamAction::kReset;
  }
  if (log_file.process == cur.process) {
    if (log_file.path < cur.path) stream.file = file;
    return StreamAction::kContinue;
  }
  if (log_file.path < cur.path) {
    stream.file = file;
    return StreamAction::kReset;
  }
  return StreamAction::kSkip;
}

void IngestModeRecord(CanonicalStream& canon, ModeStream& stream,
                      const std::vector<LogFile>& files, std::size_t file,
                      bool is_send, std::int64_t publish_ns,
                      std::span<const std::byte> payload) {
  const StreamAction action =
      SelectCanonicalStream(canon, files, file, is_send);
  if (action == StreamAction::kSkip) return;
  if (action == StreamAction::kReset) {
    stream = ModeStream{};
  }
  std::array<std::uint64_t, talos::telemetry::kDriverStationChannelCount>
      values{};
  if (!talos::telemetry::ReadDriverStation(payload, values)) return;
  if (publish_ns < stream.last_publish_ns) return;
  stream.last_publish_ns = publish_ns;
  const ModeKind mode = ModeFromDriverStation(values);
  const bool fms = values[kDsFmsAttachedIdx] != 0;
  if (stream.intervals.empty()) {
    stream.intervals.push_back({publish_ns, publish_ns, mode, fms});
    stream.last_mode = mode;
    stream.last_fms = fms;
  } else if (mode != stream.last_mode || fms != stream.last_fms) {
    if (!stream.closed_last) {
      stream.intervals.back().end_ns = publish_ns;
      if (stream.intervals.size() < kMaxTimelineModes) {
        stream.intervals.push_back({publish_ns, publish_ns, mode, fms});
      } else {
        stream.closed_last = true;
        SaturatingAdd(stream.dropped, 1);
      }
    } else {
      SaturatingAdd(stream.dropped, 1);
    }
    stream.last_mode = mode;
    stream.last_fms = fms;
  }
}

void IngestAlertRecord(CanonicalStream& canon, AlertStream& stream,
                       const std::vector<LogFile>& files, std::size_t file,
                       bool is_send, std::int64_t publish_ns,
                       const std::vector<talos::telemetry::Channel>& channels,
                       const std::vector<std::uint32_t>& alert_channels,
                       std::span<const std::byte> payload) {
  const StreamAction action =
      SelectCanonicalStream(canon, files, file, is_send);
  if (action == StreamAction::kSkip) return;
  if (action == StreamAction::kReset) {
    stream = AlertStream{};
    stream.channels.resize(alert_channels.size());
  }
  if (publish_ns < stream.last_publish_ns) return;
  stream.last_publish_ns = publish_ns;
  for (std::size_t i = 0; i < alert_channels.size(); ++i) {
    const std::uint32_t c = alert_channels[i];
    std::uint64_t raw = 0;
    if (!talos::telemetry::ReadChannel(channels[c], payload, raw)) {
      continue;
    }
    const bool active = raw != 0;
    AlertChannelState& st = stream.channels[i];
    if (active && !st.active) {
      st.active = true;
      st.start_ns = publish_ns;
    } else if (!active && st.active) {
      st.active = false;
      if (st.intervals.size() < kMaxTimelineAlerts) {
        st.intervals.push_back({st.start_ns, publish_ns});
      } else {
        SaturatingAdd(st.dropped, 1);
      }
    }
  }
}

void FinalizeModes(ModeStream& stream, std::int64_t session_end_ns,
                   std::vector<ModeInterval>& out_modes,
                   std::uint64_t& out_dropped) {
  out_modes = std::move(stream.intervals);
  out_dropped = stream.dropped;
  if (!out_modes.empty() && !stream.closed_last) {
    out_modes.back().end_ns =
        std::max(out_modes.back().start_ns, session_end_ns);
  }
  out_modes.shrink_to_fit();
  stream = ModeStream{};
}

void SortAlerts(const std::vector<Topic>& topics,
                std::vector<AlertInterval>& alerts) {
  std::sort(alerts.begin(), alerts.end(),
            [&topics](const AlertInterval& a, const AlertInterval& b) {
              if (a.start_ns != b.start_ns) return a.start_ns < b.start_ns;
              if (a.end_ns != b.end_ns) return a.end_ns < b.end_ns;
              const ChannelRef a_ref = a.channel();
              const ChannelRef b_ref = b.channel();
              return topics[a_ref.topic].channels[a_ref.channel].name <
                     topics[b_ref.topic].channels[b_ref.channel].name;
            });
}

void AppendTopicAlerts(AlertStream& stream,
                       const std::vector<std::uint32_t>& alert_channels,
                       std::uint32_t topic_idx, std::int64_t session_end_ns,
                       const std::vector<Topic>& topics,
                       std::vector<AlertInterval>& combined,
                       std::uint64_t& out_dropped) {
  for (std::size_t i = 0; i < alert_channels.size(); ++i) {
    AlertChannelState& st = stream.channels[i];
    const ChannelRef ref{topic_idx, alert_channels[i]};
    const std::size_t closed_count = st.intervals.size();
    for (const RawAlertInterval& iv : st.intervals) {
      combined.push_back(AlertInterval::Make(iv.start_ns, iv.end_ns, ref,
                                             /*active_at_end=*/false));
    }
    std::vector<RawAlertInterval>{}.swap(st.intervals);
    if (st.active) {
      if (closed_count < kMaxTimelineAlerts) {
        combined.push_back(AlertInterval::Make(
            st.start_ns, std::max(st.start_ns, session_end_ns), ref,
            /*active_at_end=*/true));
      } else {
        SaturatingAdd(st.dropped, 1);
      }
    }
    SaturatingAdd(out_dropped, st.dropped);
    if (combined.size() > kMaxTimelineAlerts) {
      SortAlerts(topics, combined);
      SaturatingAdd(out_dropped, combined.size() - kMaxTimelineAlerts);
      combined.resize(kMaxTimelineAlerts);
    }
  }
  stream = AlertStream{};
}

}  // namespace detail
}  // namespace studio::review
