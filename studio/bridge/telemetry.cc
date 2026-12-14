#include "studio/bridge/telemetry.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "studio/bridge/json_format.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry_schedule.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "talOS/telemetry/wire.h"

namespace studio {
namespace {

constexpr double kNsPerSecond = 1e9;
constexpr double kSecondsPerNs = 1e-9;
constexpr std::int64_t kNsPerMs = 1'000'000;
constexpr std::size_t kInitialTelemetryJsonBytes = 2048;

bool FinitePose(const Talos::Telemetry::Pose& pose) {
  return std::isfinite(pose.x()) && std::isfinite(pose.y()) &&
         std::isfinite(pose.z()) && std::isfinite(pose.roll()) &&
         std::isfinite(pose.pitch()) && std::isfinite(pose.yaw());
}

// A sample its kind can hold: any double (NaN and infinities are readings;
// absence is a missing sample, not a value), or a 0/1 bool.
bool ValidSample(ChannelKind kind, std::uint64_t raw) {
  return kind != Talos::Telemetry::ChannelKind_Bool || raw <= 1;
}

// Decodes a complete set of dictionary pages; false when they do not form
// one dictionary Studio can decode.
bool DecodeDictionary(const std::vector<std::string>& pages,
                      std::uint32_t channel_count,
                      std::vector<TelemetryChannelInfo>& out) {
  out.clear();
  out.reserve(channel_count);
  std::unordered_set<std::string> names;
  for (const std::string& bytes : pages) {
    const auto* frame = Talos::Telemetry::GetSizePrefixedFrame(bytes.data());
    if (frame->first_channel() != out.size()) return false;
    // The producer writes every dictionary string once, so their text fits in
    // the page; shared-offset DAGs that multiply strings past bytes.size() are
    // refused (matching studio/src/core.ts, REQ-CONTRACT-28).
    std::size_t text_budget = bytes.size();
    const auto consume_string =
        [&text_budget](const flatbuffers::String* str) -> bool {
      if (str == nullptr) return false;
      const std::size_t len = str->size();
      if (len > talos::telemetry_wire::kMaxDictionaryStringBytes ||
          len + 1 > text_budget) {
        return false;
      }
      text_budget -= len + 1;
      return true;
    };
    for (const auto* info : *frame->dictionary()) {
      if (info == nullptr || !consume_string(info->name())) return false;
      TelemetryChannelInfo channel;
      channel.name = info->name()->str();
      if (channel.name.empty() || !names.insert(channel.name).second ||
          channel.name.starts_with("derived/") ||
          info->kind() > Talos::Telemetry::ChannelKind_MAX ||
          info->alert() > Talos::Telemetry::AlertLevel_MAX) {
        return false;
      }
      if (info->unit() != nullptr) {
        if (!consume_string(info->unit())) return false;
        channel.unit = info->unit()->str();
      }
      channel.kind = info->kind();
      channel.alert = info->alert();
      if (info->labels() != nullptr) {
        if (info->labels()->size() > talos::telemetry_wire::kMaxEnumLabels ||
            info->labels()->size() > text_budget) {
          return false;
        }
        channel.labels.reserve(info->labels()->size());
        for (const auto* label : *info->labels()) {
          if (!consume_string(label)) return false;
          channel.labels.push_back(label->str());
        }
      }
      out.push_back(std::move(channel));
    }
  }
  return out.size() == channel_count;
}

}  // namespace

bool EgressBudget::available(std::size_t bytes, double rate,
                             std::int64_t now_ns) {
  if (started && now_ns > updated_ns) {
    tokens = std::min(kBurstBytes,
                      tokens + static_cast<double>(now_ns - updated_ns) *
                                   kSecondsPerNs * rate);
  }
  if (!started || now_ns > updated_ns) updated_ns = now_ns;
  started = true;
  return tokens >= static_cast<double>(bytes);
}

std::int64_t EgressBudget::wait_ns(std::size_t bytes, double rate) const {
  const auto needed = static_cast<double>(bytes);
  if (needed > kBurstBytes) return kNeverNs;
  if (tokens >= needed) return 0;
  return static_cast<std::int64_t>(
      std::ceil((needed - tokens) / rate * kNsPerSecond));
}

int ClientSendBuffer::Bytes(double share_bytes_per_second) {
  return std::max(kMinBytes, static_cast<int>(
                                 std::ceil(share_bytes_per_second * kSeconds)));
}

std::optional<int> DeadlineTimer::ArmMs(std::int64_t now_ns,
                                        std::int64_t next_ns) {
  if (due_ns > now_ns && next_ns >= due_ns) return std::nullopt;
  const std::int64_t delta_ns = std::max<std::int64_t>(1, next_ns - now_ns);
  const std::int64_t ms_i64 = (delta_ns + (kNsPerMs - 1)) / kNsPerMs;
  const int ms = static_cast<int>(
      std::min<std::int64_t>(ms_i64, std::numeric_limits<int>::max()));
  due_ns = now_ns + std::int64_t{ms} * kNsPerMs;
  return ms;
}

bool IngestTelemetry(TelemetryState& state, std::string_view payload,
                     std::int64_t monotonic_ns) {
  flatbuffers::Verifier verifier{
      reinterpret_cast<const std::uint8_t*>(payload.data()), payload.size()};
  if (!Talos::Telemetry::VerifySizePrefixedFrameBuffer(verifier)) return false;
  const auto* frame = Talos::Telemetry::GetSizePrefixedFrame(payload.data());
  if (frame == nullptr || frame->page_count() == 0 ||
      frame->page() >= frame->page_count() ||
      frame->channel_count() > talos::telemetry_wire::kMaxChannels) {
    return false;
  }

  if (frame->dictionary() != nullptr) {
    auto& pending = state.pending_dictionary;
    const auto reset_pending = [&pending] {
      pending.pages.clear();
      pending.bytes = 0;
      pending.expected_channels = 0;
      pending.received_channels = 0;
    };
    if (frame->values() != nullptr || frame->channels() != nullptr ||
        frame->absent() != nullptr ||
        payload.size() > talos::telemetry_wire::kMaxDictionaryPageBytes) {
      return false;
    }
    const auto page_entries =
        static_cast<std::uint32_t>(frame->dictionary()->size());
    if (frame->page_count() > 1 &&
        (page_entries == 0 || frame->page_count() > frame->channel_count())) {
      if (pending.stream_id == frame->stream_id() &&
          pending.dictionary_id == frame->dictionary_id()) {
        reset_pending();
      }
      return false;
    }
    if (frame->page() == 0) {
      const std::uint32_t remaining_pages = frame->page_count() - 1;
      if (frame->first_channel() != 0 ||
          page_entries > frame->channel_count() ||
          (frame->page_count() > 1 &&
           page_entries + remaining_pages > frame->channel_count()) ||
          payload.size() > kMaxPendingDictionaryBytes) {
        reset_pending();
        return false;
      }
      pending.stream_id = frame->stream_id();
      pending.dictionary_id = frame->dictionary_id();
      pending.page_count = frame->page_count();
      pending.expected_channels = frame->channel_count();
      pending.received_channels = 0;
      pending.bytes = 0;
      pending.pages.clear();
    } else if (pending.pages.size() != frame->page() ||
               pending.stream_id != frame->stream_id() ||
               pending.dictionary_id != frame->dictionary_id() ||
               pending.page_count != frame->page_count()) {
      reset_pending();  // A page went missing; wait for the next one.
      return true;
    } else {
      const std::uint32_t remaining_pages =
          pending.page_count - 1 - frame->page();
      if (frame->channel_count() != pending.expected_channels ||
          frame->first_channel() != pending.received_channels ||
          page_entries >
              pending.expected_channels - pending.received_channels ||
          pending.received_channels + page_entries + remaining_pages >
              pending.expected_channels ||
          payload.size() > kMaxPendingDictionaryBytes - pending.bytes) {
        reset_pending();
        return false;
      }
    }
    pending.pages.emplace_back(payload);
    pending.bytes += payload.size();
    pending.received_channels += page_entries;
    if (pending.pages.size() < pending.page_count) return true;

    std::vector<TelemetryChannelInfo> dictionary;
    std::vector<std::string> pages = std::move(pending.pages);
    reset_pending();
    if (!DecodeDictionary(pages, frame->channel_count(), dictionary)) {
      return false;
    }
    if (state.has_dictionary && frame->stream_id() == state.stream_id &&
        frame->dictionary_id() == state.dictionary_id) {
      return dictionary == state.dictionary;
    }
    state.has_frame = false;
    state.values.clear();
    state.present.clear();
    state.pending_tick.active = false;
    state.alerts.clear();
    for (std::uint32_t i = 0; i < dictionary.size(); ++i) {
      if (dictionary[i].alert != Talos::Telemetry::AlertLevel_None) {
        state.alerts.push_back({.channel = i});
      }
    }
    state.dictionary = std::move(dictionary);
    state.dictionary_id = frame->dictionary_id();
    state.stream_id = frame->stream_id();
    state.dictionary_pages = std::move(pages);
    state.has_dictionary = true;
    return true;
  }

  // A value page.
  auto& tick = state.pending_tick;
  const std::uint32_t count = frame->channel_count();
  const bool aligns = state.has_dictionary &&
                      frame->stream_id() == state.stream_id &&
                      frame->dictionary_id() == state.dictionary_id &&
                      count == state.dictionary.size();
  const bool same_pending_slot = aligns && tick.active && frame->page() > 0 &&
                                 tick.sequence_id == frame->sequence_id() &&
                                 tick.next_page == frame->page();
  const bool matches_pending = same_pending_slot &&
                               tick.timestamp_ns == frame->timestamp_ns() &&
                               tick.keyframe == frame->keyframe() &&
                               tick.page_count == frame->page_count();
  const auto reject_value_page = [&] {
    if (same_pending_slot) {
      ++state.incomplete_ticks;
      tick.active = false;
    }
    return false;
  };

  const auto* chassis = frame->chassis();
  if (chassis == nullptr || !FinitePose(*chassis)) {
    return reject_value_page();
  }
  const auto* channels = frame->channels();
  const auto* values = frame->values();
  const std::size_t carried = channels != nullptr ? channels->size() : 0;
  if ((values != nullptr ? values->size() : 0) != carried) {
    return reject_value_page();
  }
  for (std::size_t i = 0; i < carried; ++i) {
    if (channels->Get(i) >= count) return reject_value_page();
  }
  if (frame->absent() != nullptr) {
    for (const std::uint32_t channel : *frame->absent()) {
      if (channel >= count) return reject_value_page();
    }
  }
  if (!aligns) return true;  // Well-formed; just not usable yet.
  for (std::size_t i = 0; i < carried; ++i) {
    if (!ValidSample(state.dictionary[channels->Get(i)].kind, values->Get(i))) {
      return reject_value_page();
    }
  }

  if (frame->page() == 0) {
    if (tick.active) {
      ++state.incomplete_ticks;
      tick.active = false;
    }
    if (!frame->keyframe() && !state.has_frame) return true;
    tick.active = true;
    tick.sequence_id = frame->sequence_id();
    tick.timestamp_ns = frame->timestamp_ns();
    tick.keyframe = frame->keyframe();
    tick.page_count = frame->page_count();
    tick.next_page = 0;
    if (frame->keyframe()) {
      tick.values.assign(count, 0);
      tick.present.assign(count, 0);
    } else {
      tick.values = state.values;
      tick.present = state.present;
    }
  } else if (!matches_pending) {
    if (same_pending_slot) return reject_value_page();
    if (tick.active) ++state.incomplete_ticks;
    tick.active = false;
    return true;
  }
  for (std::size_t i = 0; i < carried; ++i) {
    tick.values[channels->Get(i)] = values->Get(i);
    tick.present[channels->Get(i)] = 1;
  }
  if (frame->absent() != nullptr) {
    for (const std::uint32_t channel : *frame->absent()) {
      tick.present[channel] = 0;
    }
  }
  ++tick.next_page;
  if (tick.next_page < tick.page_count) return true;

  tick.active = false;
  state.sequence_id = frame->sequence_id();
  state.timestamp_ns = frame->timestamp_ns();
  state.chassis = {chassis->x(),    chassis->y(),     chassis->z(),
                   chassis->roll(), chassis->pitch(), chassis->yaw()};
  state.values.swap(tick.values);
  state.present.swap(tick.present);
  for (auto& alert : state.alerts) {
    if (alert.channel < state.present.size() &&
        state.present[alert.channel] != 0 && state.values[alert.channel] != 0 &&
        (!alert.seen || state.sequence_id >= alert.sequence_id)) {
      alert.seen = true;
      alert.sequence_id = state.sequence_id;
      alert.timestamp_ns = state.timestamp_ns;
    }
  }
  state.received_monotonic_ns = monotonic_ns;
  state.has_frame = true;
  return true;
}

void ClientFeed::PumpImpl(const TelemetryState& state, std::int64_t now_ns,
                          void* afford_ctx, AffordFn afford, void* send_ctx,
                          SendFn send, const std::vector<std::uint8_t>* mask) {
  if (!state.has_dictionary) return;
  const std::size_t count = state.dictionary.size();
  if (!known_ || stream_id_ != state.stream_id ||
      dictionary_id_ != state.dictionary_id) {
    known_ = true;
    stream_id_ = state.stream_id;
    dictionary_id_ = state.dictionary_id;
    dictionary_pages_sent_ = 0;
    Resync(count);
  }
  while (dictionary_pages_sent_ < state.dictionary_pages.size()) {
    const std::string& page = state.dictionary_pages[dictionary_pages_sent_];
    if (!afford(afford_ctx, EgressBudget::framed(page.size())) ||
        !send(send_ctx, page)) {
      return;
    }
    ++dictionary_pages_sent_;
  }
  if (mask != nullptr && mask->size() != count) return;
  has_masked_alerts_ = false;
  if (alert_refresh_interval_ns_ > 0 && state.has_frame) {
    for (const auto& alert : state.alerts) {
      if (alert.channel < count && alert.channel < state.present.size() &&
          state.present[alert.channel] != 0 &&
          (mask == nullptr || (*mask)[alert.channel] != 0)) {
        has_masked_alerts_ = true;
        break;
      }
    }
  }
  // At most two steps: an intermediate activation pulse for alert channels
  // that rose and cleared while updates were coalesced, then the latest tick
  // itself (which clears them and delivers all current changes).
  for (int step = 0; step < 2; ++step) {
    const bool alert_refresh_due =
        has_values_ && alert_refresh_interval_ns_ > 0 && has_masked_alerts_ &&
        (!has_alert_refresh_ ||
         now_ns - last_alert_refresh_ns_ >= alert_refresh_interval_ns_);
    // The client holds this tick: nothing to send until the heartbeat or
    // periodic alert refresh is due.
    if (!state.has_frame ||
        (has_values_ && sequence_id_ == state.sequence_id &&
         now_ns - last_send_ns_ < kHeartbeatNs && !alert_refresh_due)) {
      return;
    }

    const bool keyframe = !has_values_;
    channels_.clear();
    raw_.clear();
    absent_.clear();
    std::uint64_t send_sequence_id = state.sequence_id;
    std::uint64_t send_timestamp_ns = state.timestamp_ns;
    const bool is_pulse =
        !keyframe &&
        CollectAlertPulse(state, mask, send_sequence_id, send_timestamp_ns);
    if (!is_pulse) {
      for (std::size_t i = 0; i < count; ++i) {
        if (mask != nullptr && (*mask)[i] == 0) continue;
        const bool is_alert =
            state.dictionary[i].alert != Talos::Telemetry::AlertLevel_None;
        if (state.present[i] != 0) {
          if (keyframe || present_[i] == 0 || values_[i] != state.values[i] ||
              (alert_refresh_due && is_alert)) {
            channels_.push_back(static_cast<std::uint32_t>(i));
            raw_.push_back(state.values[i]);
          }
        } else if (!keyframe && present_[i] != 0) {
          absent_.push_back(static_cast<std::uint32_t>(i));
        }
      }
    }
    const bool changed = keyframe || is_pulse || !channels_.empty() ||
                         !absent_.empty() || chassis_ != state.chassis;
    const bool heartbeat_due = now_ns - last_send_ns_ >= kHeartbeatNs;
    // A change inside the update interval waits; if the heartbeat is due
    // meanwhile, it restamps the tick the client holds, which is the truth
    // about the values it shows. A client whose view is unknown has no tick
    // to restamp and waits for its keyframe.
    const bool limited = changed && updated_ &&
                         now_ns - last_update_ns_ < min_update_interval_ns_;
    held_ = limited;
    if (!changed && !heartbeat_due) return;
    if (limited && (!heartbeat_due || keyframe)) return;
    if (limited) {
      channels_.clear();
      raw_.clear();
      absent_.clear();
    }

    pages_.clear();
    spans_.clear();
    std::size_t framed_total = 0;
    const TelemetryPose& pose =
        (limited || is_pulse) ? chassis_ : state.chassis;
    const talos::telemetry::PageHeader header{
        .stream_id = state.stream_id,
        .sequence_id = limited ? sequence_id_ : send_sequence_id,
        .timestamp_ns = limited ? timestamp_ns_ : send_timestamp_ns,
        .dictionary_id = state.dictionary_id,
        .channel_count = static_cast<std::uint32_t>(count)};
    const Talos::Telemetry::Pose chassis{pose.x,    pose.y,     pose.z,
                                         pose.roll, pose.pitch, pose.yaw};
    const bool encoded = talos::telemetry::EncodeValuePages(
        builder_, header, chassis, keyframe, channels_, raw_, absent_,
        [&](std::span<const std::uint8_t> page,
            const talos::telemetry::PageSpan& span) {
          pages_.emplace_back(reinterpret_cast<const char*>(page.data()),
                              page.size());
          spans_.push_back(span);
          framed_total += EgressBudget::framed(page.size());
        });
    // Neither can happen (frames_test; the channel cap); never send what
    // the client could not apply whole.
    if (!encoded ||
        static_cast<double>(framed_total) > EgressBudget::kBurstBytes) {
      return;
    }
    if (!afford(afford_ctx, framed_total)) return;
    for (std::size_t i = 0; i < pages_.size(); ++i) {
      if (!send(send_ctx, pages_[i])) {
        Resync(count);
        return;
      }
      Apply(spans_[i], keyframe && i == 0);
    }
    last_send_ns_ = now_ns;
    if (limited) return;
    if (keyframe || (!is_pulse && alert_refresh_due)) {
      has_alert_refresh_ = true;
      last_alert_refresh_ns_ = now_ns;
    }
    sequence_id_ = send_sequence_id;
    timestamp_ns_ = send_timestamp_ns;
    if (!is_pulse) chassis_ = state.chassis;
    if (changed) {
      updated_ = true;
      last_update_ns_ = now_ns;
    }
    if (!is_pulse) return;
    if (min_update_interval_ns_ > 0) {
      // The clearing tick waits one update interval so update_hz is never
      // exceeded; NextDueNs wakes the bridge when that interval ends.
      held_ = true;
      return;
    }
  }
}

std::int64_t ClientFeed::NextDueNs() const {
  if (!has_values_) return kNeverNs;
  std::int64_t due = last_send_ns_ + kHeartbeatNs;
  if (held_) {
    due = std::min(due, last_update_ns_ + min_update_interval_ns_);
  }
  if (alert_refresh_interval_ns_ > 0 && has_masked_alerts_) {
    const std::int64_t refresh =
        has_alert_refresh_ ? last_alert_refresh_ns_ + alert_refresh_interval_ns_
                           : last_send_ns_;
    const std::int64_t earliest =
        updated_ ? std::max(refresh, last_update_ns_ + min_update_interval_ns_)
                 : refresh;
    due = std::min(due, earliest);
  }
  return due;
}

bool ClientFeed::Settled(const TelemetryState& state) const {
  if (!state.has_dictionary) return true;
  if (!known_ || stream_id_ != state.stream_id ||
      dictionary_id_ != state.dictionary_id ||
      dictionary_pages_sent_ < state.dictionary_pages.size()) {
    return false;
  }
  return !state.has_frame || has_values_;
}

bool ClientFeed::current(const TelemetryState& state,
                         const std::vector<std::uint8_t>* mask) const {
  if (!known_ || !has_values_ || !state.has_frame ||
      stream_id_ != state.stream_id || dictionary_id_ != state.dictionary_id ||
      chassis_ != state.chassis || HasPendingAlertPulse(state, mask)) {
    return false;
  }
  for (std::size_t i = 0; i < state.present.size(); ++i) {
    if (mask != nullptr && (i >= mask->size() || (*mask)[i] == 0)) continue;
    if (present_[i] != state.present[i] ||
        (present_[i] != 0 && values_[i] != state.values[i])) {
      return false;
    }
  }
  return true;
}

bool ClientFeed::PulseFits(const TelemetryState& state) const {
  return state.sequence_id > sequence_id_ &&
         state.timestamp_ns > timestamp_ns_ &&
         state.timestamp_ns - timestamp_ns_ >= 2;
}

bool ClientFeed::MissedPulse(const TelemetryState& state,
                             const TelemetryState::AlertActivation& alert,
                             const std::vector<std::uint8_t>* mask) const {
  const std::uint32_t i = alert.channel;
  if (i >= present_.size() || i >= state.present.size()) return false;
  if (mask != nullptr && (i >= mask->size() || (*mask)[i] == 0)) {
    return false;
  }
  if (!alert.seen || alert.sequence_id <= sequence_id_ ||
      alert.sequence_id >= state.sequence_id) {
    return false;
  }
  const bool client_active = present_[i] != 0 && values_[i] != 0;
  const bool state_active = state.present[i] != 0 && state.values[i] != 0;
  return !client_active && !state_active;
}

bool ClientFeed::HasPendingAlertPulse(
    const TelemetryState& state, const std::vector<std::uint8_t>* mask) const {
  if (!PulseFits(state)) return false;
  return std::any_of(state.alerts.begin(), state.alerts.end(),
                     [&](const TelemetryState::AlertActivation& alert) {
                       return MissedPulse(state, alert, mask);
                     });
}

bool ClientFeed::CollectAlertPulse(const TelemetryState& state,
                                   const std::vector<std::uint8_t>* mask,
                                   std::uint64_t& pulse_seq,
                                   std::uint64_t& pulse_ts) {
  if (!PulseFits(state)) return false;
  std::uint64_t best_seq = 0;
  std::uint64_t best_ts = 0;
  for (const auto& alert : state.alerts) {
    if (!MissedPulse(state, alert, mask)) continue;
    channels_.push_back(alert.channel);
    raw_.push_back(1);
    if (alert.sequence_id > best_seq) {
      best_seq = alert.sequence_id;
      best_ts = alert.timestamp_ns;
    }
  }
  if (channels_.empty()) return false;
  pulse_seq = best_seq;
  pulse_ts = (best_ts > timestamp_ns_ && best_ts < state.timestamp_ns)
                 ? best_ts
                 : timestamp_ns_ + 1;
  return true;
}

void ClientFeed::Resync(std::size_t count) {
  has_values_ = false;
  has_alert_refresh_ = false;
  last_alert_refresh_ns_ = 0;
  has_masked_alerts_ = false;
  values_.assign(count, 0);
  present_.assign(count, 0);
}

void ClientFeed::Apply(const talos::telemetry::PageSpan& span,
                       bool starts_keyframe) {
  if (starts_keyframe) {
    std::fill(present_.begin(), present_.end(), 0);
    has_values_ = true;
  }
  for (std::size_t i = span.first_sample;
       i < span.first_sample + span.sample_count; ++i) {
    values_[channels_[i]] = raw_[i];
    present_[channels_[i]] = 1;
  }
  for (std::size_t i = span.first_absent;
       i < span.first_absent + span.absent_count; ++i) {
    present_[absent_[i]] = 0;
  }
}

void ClientFeeds::PumpImpl(const SystemGraphDocument& document,
                           const TelemetryState& state, std::int64_t now_ns,
                           double rate, void* afford_ctx, AffordFn afford,
                           void* text_ctx, SendFn send_text, void* binary_ctx,
                           SendFn send_binary, bool telemetry_first,
                           std::size_t pieces_room) {
  const std::size_t room = telemetry.Settled(state) ? pieces_room : 0;
  const auto afford_telemetry = [afford_ctx, afford, room](std::size_t bytes) {
    return afford(afford_ctx, bytes, Feed::kTelemetry, room);
  };
  const auto send_bin = [binary_ctx, send_binary](std::string_view page) {
    return send_binary(binary_ctx, page);
  };
  if (telemetry_first) {
    telemetry.Pump(state, now_ns, afford_telemetry, send_bin);
  }
  const auto afford_text = [afford_ctx, afford](std::size_t bytes) {
    return afford(afford_ctx, EgressBudget::framed(bytes), Feed::kGraph, 0);
  };
  const auto send_txt = [text_ctx, send_text](std::string_view text) {
    return send_text(text_ctx, text);
  };
  if (!graph.Pump(document, now_ns, EgressBudget::kMaxPayloadBytes, afford_text,
                  send_txt)) {
    held_since_ns_ = -1;
    if (!telemetry_first) {
      telemetry.Pump(state, now_ns, afford_telemetry, send_bin);
    }
    return;
  }
  if (telemetry_first) return;
  if (held_since_ns_ < 0) held_since_ns_ = held_sent_ns_ = now_ns;
  if (now_ns - held_sent_ns_ < kHoldNs) return;
  // Every byte telemetry spends leaves at least the reserve in the bucket,
  // which grows faster than the reserve, so the bucket never falls below
  // the reserve less the notices sent since: once that reaches G the
  // message is affordable.
  const auto reserve = static_cast<std::size_t>(
      std::min(EgressBudget::kBurstBytes,
               kGraphShare * rate * kSecondsPerNs *
                   static_cast<double>(now_ns - held_since_ns_)));
  bool sent = false;
  telemetry.Pump(
      state, now_ns,
      [afford_ctx, afford, reserve](std::size_t bytes) {
        return afford(afford_ctx, bytes + reserve, Feed::kThrottledTelemetry,
                      0);
      },
      [&](std::string_view page) {
        const bool ok = send_binary(binary_ctx, page);
        sent = sent || ok;
        return ok;
      });
  if (sent) held_sent_ns_ = now_ns;
}

bool ClientFeeds::PiecesMayGo(const TelemetryState& state) const {
  return held_since_ns_ < 0 && telemetry.Settled(state);
}

std::int64_t ClientFeeds::NextDueNs(const SystemGraphDocument& document) const {
  std::int64_t due = std::min(graph.NextDueNs(document), telemetry.NextDueNs());
  if (held_since_ns_ >= 0) due = std::min(due, held_sent_ns_ + kHoldNs);
  return due;
}

void AppendPose(std::string& out, const TelemetryPose& pose) {
  out += "{\"x\":";
  AppendTelemetryDouble(out, pose.x);
  out += ",\"y\":";
  AppendTelemetryDouble(out, pose.y);
  out += ",\"z\":";
  AppendTelemetryDouble(out, pose.z);
  out += ",\"roll\":";
  AppendTelemetryDouble(out, pose.roll);
  out += ",\"pitch\":";
  AppendTelemetryDouble(out, pose.pitch);
  out += ",\"yaw\":";
  AppendTelemetryDouble(out, pose.yaw);
  out += '}';
}

std::string TelemetryJson(const TelemetryState& state,
                          std::int64_t now_monotonic_ns) {
  std::string out;
  out.reserve(kInitialTelemetryJsonBytes);
  out += "{\"kind\":\"talos.telemetry\",\"version\":";
  out += std::to_string(kTelemetryVersion);
  out += ",\"stream_id\":";
  AppendU64(out, state.stream_id);
  out += ",\"sequence_id\":";
  AppendU64(out, state.sequence_id);
  out += ",\"timestamp_ns\":";
  AppendU64(out, state.timestamp_ns);
  out += ",\"dictionary_id\":";
  out += std::to_string(state.dictionary_id);
  out += ",\"age_ms\":";
  const std::int64_t age_ms =
      now_monotonic_ns > state.received_monotonic_ns
          ? (now_monotonic_ns - state.received_monotonic_ns) / kNsPerMs
          : 0;
  out += std::to_string(age_ms);
  out += ",\"chassis\":";
  AppendPose(out, state.chassis);
  // Keyed by name (unique by the producer's construction-time check) so a
  // reader goes straight to
  // doc["channels"]["pose_estimator/state/velocity/vx_mps"]["value"];
  // members stay in dictionary order.
  out += ",\"channels\":{";
  for (std::size_t i = 0; i < state.dictionary.size(); ++i) {
    if (i != 0) out += ',';
    const TelemetryChannelInfo& channel = state.dictionary[i];
    const bool present = i < state.present.size() && state.present[i] != 0;
    AppendEscaped(out, channel.name);
    out += ":{\"value\":";
    if (present) {
      AppendSample(out, channel.kind, state.values[i]);
    } else {
      out += "null";
    }
    out += ",\"unit\":";
    AppendEscaped(out, channel.unit);
    // Enum channels name their value, but only in range: an out-of-range
    // code is a number, not a label waiting to be invented.
    if (present && !channel.labels.empty() &&
        channel.kind != Talos::Telemetry::ChannelKind_Double &&
        state.values[i] < channel.labels.size()) {
      out += ",\"label\":";
      AppendEscaped(out, channel.labels[state.values[i]]);
    }
    out += '}';
  }
  out += "}}";
  return out;
}

std::string ChannelsJson(const TelemetryState& state) {
  std::string out;
  out.reserve(kInitialTelemetryJsonBytes);
  AppendChannelsDocument(out, state.stream_id, state.dictionary_id,
                         state.dictionary);
  return out;
}

}  // namespace studio
