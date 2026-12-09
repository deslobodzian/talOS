#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "talOS/events/input_replay.h"
#include "talOS/events/input_replay_internal.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/session_manifest.h"

namespace talos::event::detail {

SessionManifestInfo LoadManifestInfo(const std::filesystem::path& directory,
                                     std::uint64_t session_id) {
  const std::optional<std::string> text = session_manifest::ReadText(directory);
  if (!text) {
    return {};
  }
  const auto error = [&](std::string_view what) {
    return std::runtime_error(
        "cannot read the session manifest " +
        (directory / session_manifest::kFileName).string() + ": " +
        std::string{what});
  };
  session_manifest::Fields manifest;
  try {
    manifest = session_manifest::Parse(*text);
  } catch (const session_manifest::ManifestError& e) {
    throw error(e.what());
  }
  if (manifest.session_id != session_id) {
    return {};
  }
  std::map<std::string, ManifestMarks> names;
  for (const session_manifest::Member& node : manifest.nodes) {
    const bool legacy_gap =
        node.log_gap && (!node.gap_logs.has_value() || node.gap_logs->empty());
    const bool legacy_failed =
        node.recorder_failed && !node.recorder_failed_logs.has_value();
    const bool needs_log_paths = node.log_capped || legacy_gap || legacy_failed;
    if (needs_log_paths) {
      if (!node.log_paths) {
        throw error("a marked member's log_paths is not an array of strings");
      }
      for (const std::string& log : *node.log_paths) {
        ManifestMarks& marks =
            names[std::filesystem::path{log}.filename().string()];
        if (legacy_gap) {
          marks.log_gap = true;
        }
        if (node.log_capped) {
          marks.log_capped = true;
        }
        if (legacy_failed) {
          marks.recorder_failed = true;
        }
      }
    }
    if (node.gap_logs) {
      for (const std::string& log : *node.gap_logs) {
        names[std::filesystem::path{log}.filename().string()].log_gap = true;
      }
    }
    if (node.recorder_failed_logs) {
      for (const std::string& log : *node.recorder_failed_logs) {
        names[std::filesystem::path{log}.filename().string()].recorder_failed =
            true;
      }
    }
  }
  return SessionManifestInfo{.marks = std::move(names),
                             .nodes = std::move(manifest.nodes)};
}

void BuildReplayedTimeline(std::string_view replayed,
                           SessionBuildState& state) {
  // Cross-check the replayed program's own receipts against other logs sharing
  // (topic, sequence) before replacing those topics' messages with `own`.
  for (const auto& [key, own_idx] : state.own_seen) {
    const auto other = state.seen.find(key);
    if (other == state.seen.end()) {
      continue;
    }
    const RecordedMessage& a = state.own[own_idx];
    const RecordedMessage& b = state.messages[other->second];
    const std::size_t n = state.topics[a.topic].message_bytes;
    if (state.own_publish_ns[own_idx] != b.time.nanos() ||
        !std::equal(
            state.bytes.begin() + static_cast<std::ptrdiff_t>(a.offset),
            state.bytes.begin() + static_cast<std::ptrdiff_t>(a.offset + n),
            state.bytes.begin() + static_cast<std::ptrdiff_t>(b.offset))) {
      throw ReplayError(
          "conflicting records for topic '" + state.topics[a.topic].name +
          "' sequence " + std::to_string(a.sequence) +
          " across session logs (different publish time or payload; a segment "
          "may have been re-created outside a launcher session)");
    }
  }
  // A topic the replayed program watched is fed exclusively from its receipts.
  std::erase_if(state.messages, [&](const RecordedMessage& message) {
    return state.watched_by_replayed[message.topic];
  });

  // Synthesize drains and firings from the program's own dispatches, run by
  // run (oldest origin first).
  struct Run {
    MonotonicTime origin;
    const std::string* log;
    const std::vector<OwnDispatch>* dispatches;
  };
  std::vector<Run> runs;
  runs.reserve(state.own_runs.size());
  for (const auto& [log, run] : state.own_runs) {
    runs.push_back({run.first, &log, &run.second});
  }
  std::stable_sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) {
    return a.origin < b.origin;
  });

  std::map<std::uint32_t, std::uint64_t> earlier_runs_highest;
  std::vector<OwnDispatch> script;
  std::set<std::size_t> run_starts;
  for (const Run& run : runs) {
    run_starts.insert(script.size());
    std::map<std::uint32_t, std::uint64_t> highest = earlier_runs_highest;
    for (const OwnDispatch& dispatch : *run.dispatches) {
      if (dispatch.firing) {
        continue;
      }
      const RecordedMessage& message = state.own[dispatch.receipt];
      const auto earlier = earlier_runs_highest.find(message.topic);
      if (earlier != earlier_runs_highest.end() &&
          message.sequence <= earlier->second) {
        throw ReplayError(
            "non-monotonic sequence on topic '" +
            state.topics[message.topic].name + "' across the runs of " +
            std::string{replayed} + ": " + *run.log + " received sequence " +
            std::to_string(message.sequence) + ", published " +
            std::to_string(state.own_publish_ns[dispatch.receipt]) +
            " ns, after an earlier run received sequence " +
            std::to_string(earlier->second) +
            " (a segment may have been re-created outside a launcher "
            "session)");
      }
      std::uint64_t& top = highest[message.topic];
      top = std::max(top, message.sequence);
    }
    earlier_runs_highest = std::move(highest);
    script.insert(script.end(), run.dispatches->begin(), run.dispatches->end());
  }

  std::vector<std::optional<MonotonicTime>> next_firing(script.size() + 1);
  for (std::size_t k = script.size(); k-- > 0;) {
    next_firing[k] =
        script[k].firing ? script[k].event_time : next_firing[k + 1];
  }

  struct Drain {
    std::size_t first{0};  // in the script
    std::optional<MonotonicTime> time;
    MonotonicTime published = MonotonicTime::min();
    MonotonicTime after_firing;
    bool follows{false};
  };
  std::vector<Drain> drains;
  std::vector<std::uint64_t> drain_at(script.size(), 0);
  constexpr std::size_t kUnseen = std::numeric_limits<std::size_t>::max();
  std::vector<std::size_t> first(state.own.size(), kUnseen);
  MonotonicTime after_firing = MonotonicTime::min();
  const OwnDispatch* previous = nullptr;
  for (std::size_t k = 0; k < script.size(); ++k) {
    const OwnDispatch& dispatch = script[k];
    if (dispatch.firing) {
      state.firings.push_back({dispatch.event_time, dispatch.source,
                               static_cast<std::uint64_t>(drains.size()),
                               dispatch.coalesced_through});
      after_firing = std::max(after_firing, dispatch.event_time);
      previous = nullptr;
      continue;
    }
    const MonotonicTime published =
        MonotonicTime::from_nanos(state.own_publish_ns[dispatch.receipt]);
    const bool prompt = dispatch.event_time == published;
    bool joins = previous != nullptr && dispatch.source >= previous->source;
    if (joins) {
      const Drain& current = drains.back();
      joins = prompt         ? published <= current.time.value_or(previous->now)
              : current.time ? *current.time == dispatch.event_time
                             : current.published <= dispatch.event_time &&
                                   dispatch.event_time <= previous->now &&
                                   next_firing[k] != dispatch.event_time;
    }
    if (!joins) {
      // Pull trailing prompt receipts dispatched at or after this woken
      // drain's event_time into this drain so sequence watchers stay aligned.
      std::size_t begins = k;
      if (previous != nullptr && dispatch.source >= previous->source &&
          !prompt && drains.back().time.has_value() &&
          next_firing[k] != dispatch.event_time) {
        Drain& before = drains.back();
        while (begins > before.first + 1 &&
               script[begins - 1].event_time ==
                   MonotonicTime::from_nanos(
                       state.own_publish_ns[script[begins - 1].receipt]) &&
               script[begins - 1].now >= dispatch.event_time) {
          --begins;
        }
        if (begins < k) {
          before.published = MonotonicTime::min();
          for (std::size_t j = before.first; j < begins; ++j) {
            const MonotonicTime sent = MonotonicTime::from_nanos(
                state.own_publish_ns[script[j].receipt]);
            if (script[j].event_time == sent) {
              before.published = std::max(before.published, sent);
            }
          }
        }
      }
      drains.push_back(
          {.first = begins,
           .after_firing = after_firing,
           .follows = previous != nullptr && !run_starts.contains(k)});
      for (std::size_t j = begins; j < k; ++j) {
        drains.back().published = std::max(
            drains.back().published,
            MonotonicTime::from_nanos(state.own_publish_ns[script[j].receipt]));
        drain_at[j] = drains.size();
      }
    }
    Drain& current = drains.back();
    if (prompt) {
      current.published = std::max(current.published, published);
    } else {
      current.time = dispatch.event_time;
    }
    drain_at[k] = drains.size();
    if (first[dispatch.receipt] == kUnseen) {
      first[dispatch.receipt] = k;
    }
    previous = &dispatch;
  }

  std::vector<MonotonicTime> instants(drains.size() + 1);
  std::vector<bool> passes(drains.size() + 1, false);
  MonotonicTime instant = MonotonicTime::min();
  for (std::size_t d = 0; d < drains.size(); ++d) {
    const Drain& live = drains[d];
    instant = std::max({live.time.value_or(live.published), live.published,
                        live.after_firing, instant});
    const std::optional<MonotonicTime>& deadline = next_firing[live.first];
    if (deadline && *deadline >= live.after_firing) {
      instant = std::min(instant, *deadline);
    }
    instants[d + 1] = instant;
    passes[d + 1] = live.time.has_value() && deadline == live.time;
  }

  // Enforce per-topic sequence order on feed positions when a latest-only
  // watcher received a later sequence before an ordered watcher took earlier
  // ones.
  std::vector<std::size_t> by_sequence(state.own.size());
  std::iota(by_sequence.begin(), by_sequence.end(), std::size_t{0});
  std::sort(by_sequence.begin(), by_sequence.end(),
            [&](std::size_t a, std::size_t b) {
              return std::tie(state.own[a].topic, state.own[a].sequence) >
                     std::tie(state.own[b].topic, state.own[b].sequence);
            });
  std::optional<std::uint32_t> topic;
  std::size_t earliest = kUnseen;
  for (const std::size_t receipt : by_sequence) {
    if (topic != state.own[receipt].topic) {
      topic = state.own[receipt].topic;
      earliest = kUnseen;
    }
    earliest = std::min(earliest, first[receipt]);
    first[receipt] = earliest;
  }

  for (std::size_t d = 1; d <= drains.size(); ++d) {
    state.drains.push_back({.instant = instants[d],
                            .timer_pass = passes[d],
                            .follows = drains[d - 1].follows});
  }

  std::map<std::pair<std::uint32_t, std::uint16_t>, std::uint64_t> placed;
  for (std::size_t k = 0; k < script.size(); ++k) {
    const OwnDispatch& dispatch = script[k];
    if (dispatch.firing) {
      continue;
    }
    const std::uint64_t d = drain_at[k];
    const RecordedMessage& message = state.own[dispatch.receipt];
    RecordedDrain& live = state.drains[d - 1];
    live.receipts.push_back({.topic = message.topic,
                             .watcher = dispatch.watcher,
                             .sequence = message.sequence,
                             .position = k});
    const auto [at, inserted] =
        placed.try_emplace({message.topic, dispatch.watcher}, d);
    if (!inserted && at->second == d) {
      continue;
    }
    at->second = d;
    live.cursors.push_back(
        {.topic = message.topic,
         .watcher = dispatch.watcher,
         .next_sequence =
             message.sequence - std::min(dispatch.dropped, message.sequence)});
  }

  for (std::size_t receipt = 0; receipt < state.own.size(); ++receipt) {
    const std::size_t k = first[receipt];
    const RecordedDrain& live = state.drains[drain_at[k] - 1];
    RecordedMessage& message = state.own[receipt];
    message.delivered = live.instant;
    message.drain = drain_at[k];
    message.position = k;
    message.time = std::min(
        live.instant, MonotonicTime::from_nanos(state.own_publish_ns[receipt]));
  }

  state.messages.insert(state.messages.end(), state.own.begin(),
                        state.own.end());
  for (std::size_t t = 0; t < state.topics.size(); ++t) {
    if (state.watched_by_replayed[t]) {
      state.topics[t].recorded_by = replayed;
    }
  }
}

void EvaluateSessionCompleteness(const std::vector<std::string>& log_paths,
                                 SessionBuildState& state) {
  const std::filesystem::path directory =
      std::filesystem::path{log_paths.front()}.parent_path();
  const SessionManifestInfo manifest_info = LoadManifestInfo(
      directory.empty() ? std::filesystem::path{"."} : directory,
      state.session_id);
  const std::map<std::string, ManifestMarks>& marked = manifest_info.marks;

  std::set<std::string> exited;
  for (const ReadLog& log : state.logs) {
    if (log.exit) {
      exited.insert(log.path);
    }
  }

  const auto cap_refusal = [&](const std::string& file) -> std::string {
    const std::string log = LogOfFile(file);
    if (const std::string marker = log::CappedMarkerPath(log);
        std::filesystem::exists(marker)) {
      return marker + " exists: no GAP record marks what the byte cap cost it";
    }
    const auto marks =
        marked.find(std::filesystem::path{log}.filename().string());
    if (marks != marked.end() && marks->second.log_capped) {
      return "the session manifest marks its member log_capped: no GAP "
             "record marks what the byte cap cost it";
    }
    return {};
  };

  const auto hard_refusal = [&](const std::string& file) -> std::string {
    const std::string log = LogOfFile(file);
    const auto marks =
        marked.find(std::filesystem::path{log}.filename().string());
    if (marks == marked.end()) {
      return {};
    }
    if (marks->second.log_gap && !exited.contains(log)) {
      return "the session manifest marks its member log_gap, and its run's "
             "log has no EXIT record: a gap its process's end cut short has "
             "no GAP record";
    }
    if (marks->second.recorder_failed && !exited.contains(log)) {
      return "the session manifest marks its member recorder_failed, and its "
             "run's log has no EXIT record: a recorder that failed (a disk "
             "error) ends capture with no GAP record";
    }
    return {};
  };

  // True when session logs hold every sequence of `topic` in `[from, to)`.
  const auto held = [&](std::uint32_t topic, std::uint64_t from,
                        std::uint64_t to) {
    if (to < from) {
      return false;
    }
    const auto first = state.seen.lower_bound({topic, from});
    const auto last = state.seen.lower_bound({topic, to});
    return static_cast<std::uint64_t>(std::distance(first, last)) == to - from;
  };

  struct LogVerdict {
    std::string base_log;
    std::string cap_sign;
    std::string hard_sign;
  };
  std::vector<LogVerdict> verdicts;
  verdicts.reserve(state.logs.size());
  for (const ReadLog& log : state.logs) {
    const std::string base_log = LogOfFile(log.path);
    const std::string cap_sign = cap_refusal(log.path);
    std::string hard_sign = hard_refusal(log.path);
    if (hard_sign.empty() && !log.segment_refusal.empty() &&
        !(log.head_missing_only && !cap_sign.empty())) {
      hard_sign = log.segment_refusal;
    }
    verdicts.push_back({base_log, cap_sign, hard_sign});
  }

  std::set<std::string> read_base_names;
  std::set<std::string> dirty_base_names;
  for (std::size_t i = 0; i < state.logs.size(); ++i) {
    const ReadLog& log = state.logs[i];
    const LogVerdict& v = verdicts[i];
    const std::string base_name =
        std::filesystem::path{v.base_log}.filename().string();
    read_base_names.insert(base_name);
    if (!v.cap_sign.empty() || !v.hard_sign.empty() ||
        !log.segment_refusal.empty() || log.gap.has_value() || log.truncated ||
        !exited.contains(v.base_log)) {
      dirty_base_names.insert(base_name);
    }
  }
  const auto is_clean_exited_base = [&](const std::string& log_path) {
    const std::string name =
        std::filesystem::path{log_path}.filename().string();
    return read_base_names.contains(name) && !dirty_base_names.contains(name);
  };

  std::map<std::string, std::vector<std::size_t>> manifest_members_by_log;
  for (std::size_t idx = 0; idx < manifest_info.nodes.size(); ++idx) {
    const session_manifest::Member& member = manifest_info.nodes[idx];
    const auto index_paths =
        [&](const std::optional<std::vector<std::string>>& paths) {
          if (!paths) {
            return;
          }
          for (const std::string& p : *paths) {
            auto& list = manifest_members_by_log
                [std::filesystem::path{p}.filename().string()];
            if (std::find(list.begin(), list.end(), idx) == list.end()) {
              list.push_back(idx);
            }
          }
        };
    index_paths(member.log_paths);
    index_paths(member.gap_logs);
    index_paths(member.recorder_failed_logs);
  }

  const auto writer_member_complete = [&](const std::string& base_log) {
    const std::string name =
        std::filesystem::path{base_log}.filename().string();
    const auto it = manifest_members_by_log.find(name);
    if (it == manifest_members_by_log.end()) {
      return true;
    }
    for (const std::size_t idx : it->second) {
      const session_manifest::Member& member = manifest_info.nodes[idx];
      if (member.log_capped || member.recorder_failed) {
        return false;
      }
      if (member.log_gap &&
          (!member.gap_logs.has_value() || member.gap_logs->empty()) &&
          !member.log_paths.has_value()) {
        return false;
      }
      if (member.log_paths) {
        for (const std::string& p : *member.log_paths) {
          if (!is_clean_exited_base(p)) {
            return false;
          }
        }
      }
      if (member.gap_logs) {
        for (const std::string& p : *member.gap_logs) {
          if (!is_clean_exited_base(p)) {
            return false;
          }
        }
      }
      if (member.recorder_failed_logs) {
        for (const std::string& p : *member.recorder_failed_logs) {
          if (!is_clean_exited_base(p)) {
            return false;
          }
        }
      }
    }
    return true;
  };

  // A non-replayed topic whose writer logs and manifest member are complete
  // and contiguous from sequence 0 through max_seq ignores reader-only faults.
  std::vector<bool> writer_complete(state.topics.size(), false);
  for (std::size_t topic = 0; topic < state.topics.size(); ++topic) {
    if (state.watched_by_replayed[topic] || state.has_unconsumed_incomplete) {
      continue;
    }
    bool has_writer = false;
    bool all_writers_complete = true;
    for (std::size_t i = 0; i < state.logs.size(); ++i) {
      const ReadLog& log = state.logs[i];
      const bool is_writer = std::any_of(
          log.topics.begin(), log.topics.end(), [&](const LogTopic& entry) {
            return entry.topic == topic && entry.writer;
          });
      if (!is_writer) {
        continue;
      }
      has_writer = true;
      const LogVerdict& v = verdicts[i];
      if (!v.cap_sign.empty() || !v.hard_sign.empty() ||
          !log.segment_refusal.empty() || log.gap.has_value() ||
          log.truncated || !exited.contains(v.base_log) ||
          !writer_member_complete(v.base_log)) {
        all_writers_complete = false;
        break;
      }
      for (const Stretch& stretch : log.damage) {
        if (stretch.topic != topic) {
          continue;
        }
        if (!(stretch.recoverable && stretch.to.has_value() &&
              held(static_cast<std::uint32_t>(topic), stretch.from,
                   *stretch.to))) {
          all_writers_complete = false;
          break;
        }
      }
      if (!all_writers_complete) {
        break;
      }
    }
    if (!has_writer || !all_writers_complete) {
      continue;
    }
    const auto t = static_cast<std::uint32_t>(topic);
    const auto first_msg = state.seen.lower_bound({t, 0});
    const auto last_msg =
        state.seen.upper_bound({t, std::numeric_limits<std::uint64_t>::max()});
    if (first_msg == last_msg) {
      writer_complete[topic] = true;
    } else {
      const std::uint64_t max_seq = std::prev(last_msg)->first.second;
      writer_complete[topic] =
          max_seq < std::numeric_limits<std::uint64_t>::max() &&
          held(t, 0, max_seq + 1);
    }
  }

  for (std::size_t i = 0; i < state.logs.size(); ++i) {
    const ReadLog& log = state.logs[i];
    const std::string& base_log = verdicts[i].base_log;
    const std::string& cap_sign = verdicts[i].cap_sign;
    const std::string& hard_sign = verdicts[i].hard_sign;
    for (const LogTopic& entry : log.topics) {
      const std::uint32_t topic = entry.topic;
      const bool watched_here = entry.watched_by_replayed;
      if (state.watched_by_replayed[topic] && !watched_here) {
        continue;
      }
      const bool log_writes_topic = std::any_of(
          log.topics.begin(), log.topics.end(), [&](const LogTopic& other) {
            return other.topic == topic && other.writer;
          });
      if (!log_writes_topic && writer_complete[topic]) {
        continue;
      }
      RecordedTopic& fed = state.topics[topic];
      const auto loss = [&](MonotonicTime at,
                            std::optional<std::uint64_t> damage_offset) {
        if (!fed.first_gap || at < *fed.first_gap) {
          fed.first_gap = at;
          fed.first_gap_log = log.path;
          fed.first_gap_damage_offset = damage_offset;
        }
      };
      if (log.gap.has_value()) {
        loss(*log.gap, std::nullopt);
      }
      std::string reason = hard_sign;
      for (const Stretch& stretch : log.damage) {
        if (stretch.topic != topic ||
            (stretch.recoverable && stretch.to.has_value() &&
             held(topic, stretch.from, *stretch.to))) {
          continue;
        }
        if (stretch.bound.has_value()) {
          loss(*stretch.bound, stretch.offset);
        } else if (reason.empty()) {
          reason = "records are lost between intact ones at byte " +
                   std::to_string(stretch.offset) + ", and nothing " +
                   "bounds when they were to be fed (" +
                   (watched_here ? "the program's own receipts, fed at their "
                                   "drains' times"
                                 : "no intact receipt of the topic precedes "
                                   "them, and the session's logs do not hold "
                                   "every message they could be") +
                   ")";
        }
      }
      if (!reason.empty() && fed.refused_log.empty()) {
        fed.refused_log = log.path;
        fed.refused_reason = reason;
      }
      if (!cap_sign.empty()) {
        if (fed.capped_log.empty()) {
          fed.capped_log = log.path;
          fed.capped_reason = cap_sign;
        }
        if (std::find(fed.capped_logs.begin(), fed.capped_logs.end(),
                      base_log) == fed.capped_logs.end()) {
          fed.capped_logs.push_back(base_log);
        }
      }
    }
  }

  if (state.replayed_run_timed) {
    const std::string& log = state.replayed_run_log;
    const std::string head = log::LogSegmentPath(log, 0);
    if (!state.replayed_run_from_head) {
      const std::string marker = log::CappedMarkerPath(log);
      const auto marks =
          marked.find(std::filesystem::path{log}.filename().string());
      const bool capped = std::filesystem::exists(marker) ||
                          (marks != marked.end() && marks->second.log_capped);
      if (!state.replayed_run_skipped_incomplete.empty()) {
        state.run_start_refused_log = state.replayed_run_first_read;
        state.run_start_refused_reason =
            "its earlier segment could not be read (its header is "
            "incomplete): " +
            state.replayed_run_skipped_incomplete +
            ", which may have held the first timer firing the run start is "
            "read from, and a later segment's first firing may be whole "
            "periods after it";
      } else if (std::filesystem::exists(head)) {
        state.run_start_refused_log = state.replayed_run_first_read;
        state.run_start_refused_reason =
            "its first segment could not be read (its header is "
            "incomplete): " +
            head +
            ", which may have held the first timer firing the run start is "
            "read from, and a later segment's first firing may be whole "
            "periods after it";
      } else if (capped) {
        const std::string sign =
            std::filesystem::exists(marker)
                ? marker + " exists: the byte cap deleted its first segment "
                : "the session manifest marks its member log_capped: the byte "
                  "cap deleted its first segment ";
        state.run_start_capped_log = state.replayed_run_first_read;
        state.run_start_capped_base_log = log;
        state.run_start_capped_reason =
            sign + head +
            ", which may have held the first timer firing the run start is "
            "read from, and a later segment's first firing may be whole "
            "periods after it";
      } else {
        state.run_start_refused_log = state.replayed_run_first_read;
        state.run_start_refused_reason =
            "its first segment is gone: " + head +
            ", which may have held the first timer firing the run start is "
            "read from, and a later segment's first firing may be whole "
            "periods after it";
      }
    }
    if (state.run_start_refused_log.empty()) {
      if (!state.replayed_run_fired && !state.replayed_run_broken.empty()) {
        state.run_start_refused_log = state.replayed_run_broken;
        state.run_start_refused_reason =
            "it does not continue the segment of " + log +
            " read before it (a segment between them is missing or could not "
            "be read), which may have held the first timer firing the run "
            "start is read from, and none was read before it";
      } else if (!state.replayed_run_fired && !state.replayed_run_dispatch) {
        state.run_start_refused_log = state.replayed_run_first_read;
        state.run_start_refused_reason =
            "it holds no record of its run: nothing gives its start or its end";
      } else if (!state.replayed_run_fired && state.replayed_run_loss) {
        state.run_start_refused_log = state.replayed_run_first_read;
        state.run_start_refused_reason =
            "it holds no timer firing that gives its run start, and a loss in "
            "it (a GAP record or damaged stretch, from " +
            std::to_string(state.replayed_run_loss->nanos()) +
            " ns) may hold the run's firings";
      }
    }
  }

  for (const RecordedMessage& message : state.messages) {
    ++state.topics[message.topic].message_count;
  }
  state.loop_start =
      state.replayed_run ? state.replayed_run->first : state.start;
  state.run_start =
      state.replayed_run ? state.replayed_run->second : state.start;
  state.loop_end = state.replayed_end.value_or(state.end);

  std::sort(state.messages.begin(), state.messages.end(),
            [&state](const RecordedMessage& a, const RecordedMessage& b) {
              return std::tie(a.delivered, a.drain, a.position, a.time,
                              state.topics[a.topic].name, a.sequence) <
                     std::tie(b.delivered, b.drain, b.position, b.time,
                              state.topics[b.topic].name, b.sequence);
            });
}

}  // namespace talos::event::detail
