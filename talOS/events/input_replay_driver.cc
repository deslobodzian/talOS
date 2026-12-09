#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/input_replay.h"

namespace talos::event::detail {

InputReplayReport ReplayInputsOnCore(SimulatedEventLoopCore& loop,
                                     SimulationEnvironment& environment,
                                     const RecordedSession& session,
                                     InputReplayOptions options) {
  if (loop.start_time() != session.loop_start()) {
    throw std::logic_error(
        "input replay needs a loop that starts at the recorded origin "
        "(RecordedSession::loop_start)");
  }
  const bool allow_capped = session.allow_capped() || options.allow_capped;
  if (!session.run_start_refused_log().empty()) {
    throw ReplayError("input replay refuses " +
                      session.run_start_refused_log() +
                      ", which the replayed program's run start would be "
                      "read from: " +
                      session.run_start_refused_reason());
  }
  InputReplayReport report;
  const auto note_capped = [&](const std::string& log) {
    if (std::find(report.capped_logs.begin(), report.capped_logs.end(), log) ==
        report.capped_logs.end()) {
      report.capped_logs.push_back(log);
    }
  };
  if (!session.run_start_capped_log().empty()) {
    if (!allow_capped) {
      throw ReplayError("input replay refuses " +
                        session.run_start_capped_log() +
                        ", which the replayed program's run start would be "
                        "read from: " +
                        session.run_start_capped_reason());
    }
    note_capped(session.run_start_capped_base_log());
  }

  std::vector<SimulatedChannel*> channels(session.topics().size(), nullptr);
  std::vector<std::size_t> fed_index(session.topics().size(), 0);
  // The program's watchers of each fed topic, in registration order.
  std::vector<std::vector<std::uint16_t>> watchers(session.topics().size());
  const Manifest& manifest = loop.manifest();
  const auto sends = [&](std::string_view topic) {
    for (const Registration& registration : manifest) {
      if (registration.kind == SourceKind::SENDER &&
          registration.name == topic) {
        return true;
      }
    }
    return false;
  };

  for (const Registration& registration : manifest) {
    if (registration.kind != SourceKind::WATCHER || sends(registration.name)) {
      continue;
    }
    const RecordedTopic* topic = MatchRecordedTopic(session, registration);
    if (topic == nullptr) {
      report.unrecorded.push_back(registration.name);
      continue;
    }
    if (!topic->refused_log.empty()) {
      throw ReplayError("input replay refuses " + topic->refused_log +
                        ", which topic '" + topic->name +
                        "' would be fed from: " + topic->refused_reason);
    }
    if (!topic->capped_log.empty()) {
      if (!allow_capped) {
        throw ReplayError("input replay refuses " + topic->capped_log +
                          ", which topic '" + topic->name +
                          "' would be fed from: " + topic->capped_reason);
      }
      for (const std::string& log : topic->capped_logs) {
        note_capped(log);
      }
    }
    const auto index =
        static_cast<std::size_t>(topic - session.topics().data());
    watchers[index].push_back(registration.id);
    if (channels[index] != nullptr) {
      continue;  // watched twice
    }
    channels[index] = &environment.channel(
        registration.name, registration.message_bytes, registration.schema);
    fed_index[index] = report.fed.size();
    report.fed.push_back({topic->name, topic->recorded_by, 0});
    if (topic->first_gap.has_value() &&
        *topic->first_gap <= session.loop_end() &&
        (!report.stopped_at_gap.has_value() ||
         *topic->first_gap < report.stopped_at_gap->at)) {
      report.stopped_at_gap = InputReplayReport::Gap{
          topic->name, topic->first_gap_log, *topic->first_gap,
          topic->first_gap_damage_offset};
    }
  }
  if (allow_capped && !report.capped_logs.empty()) {
    WarnCappedReplay(report.capped_logs);
  }

  // Nothing at or past the gap is fed or run: stop 1 ns before it.
  const bool gap_at_min = report.stopped_at_gap.has_value() &&
                          report.stopped_at_gap->at == MonotonicTime::min();
  const MonotonicTime end =
      report.stopped_at_gap.has_value()
          ? (report.stopped_at_gap->at > MonotonicTime::min()
                 ? report.stopped_at_gap->at - Duration{1}
                 : MonotonicTime::min())
          : session.loop_end();

  // `SimulatedEventLoopCore::monotonic_now` equivalent outside dispatch:
  // registration opens until the first run_until, then now_impl().
  const auto loop_now = [&]() -> MonotonicTime {
    return loop.started() ? loop.now_impl() : loop.start_time();
  };

  if (!gap_at_min && end >= session.run_start()) {
    if (session.run_start() > MonotonicTime::min()) {
      loop.run_until(session.run_start() - Duration{1});
    }
    const std::vector<RecordedMessage>& messages = session.messages();
    const std::vector<RecordedFiring>& firings = session.firings();
    std::size_t next_firing = 0;
    std::uint64_t fed_drains = 0;

    const auto reach = [&](MonotonicTime at) {
      if (at > loop_now()) {
        loop.run_until(at - Duration{1});
        if (loop_now() < at) {
          loop.advance_until(at);
        }
      }
    };

    const auto fire = [&](MonotonicTime until, bool inclusive) {
      for (; next_firing < firings.size(); ++next_firing) {
        const RecordedFiring& firing = firings[next_firing];
        if (firing.drains_before > fed_drains || firing.deadline > end ||
            firing.deadline > until ||
            (!inclusive && firing.deadline == until)) {
          break;
        }
        reach(firing.deadline);
        if (!InputReplayAccess::run_timers_found_at(
                loop, firing.timer,
                std::max(loop_now(), firing.coalesced_through)) &&
            report.unmade_firings++ == 0) {
          report.first_unmade_firing = firing;
        }
      }
    };

    const auto publish = [&](const RecordedMessage& message) {
      SimulatedChannel& channel = *channels[message.topic];
      if (message.drain != 0) {
        InputReplayAccess::skip_to(channel, message.sequence);
      }
      channel.publish(session.payload(message), message.time);
      ++report.fed[fed_index[message.topic]].messages;
    };

    const std::vector<RecordedDrain>& drains = session.drains();
    const std::size_t cap = loop.max_messages_per_tick();
    const auto watcher_of =
        [&](std::uint32_t topic,
            std::uint16_t watcher) -> std::optional<std::uint16_t> {
      if (channels[topic] == nullptr || watcher >= watchers[topic].size()) {
        return std::nullopt;
      }
      return watchers[topic][watcher];
    };

    bool after_drain = false;
    std::uint64_t next_drain = 1;
    std::size_t msg_index = 0;

    const auto apply_cursors = [&](const RecordedDrain& d) {
      for (const RecordedCursor& cursor : d.cursors) {
        const std::optional<std::uint16_t> id =
            watcher_of(cursor.topic, cursor.watcher);
        if (!id) {
          continue;
        }
        const std::uint64_t unread =
            InputReplayAccess::next_sequence(loop, *id);
        if (unread == channels[cursor.topic]->next_sequence() &&
            cursor.next_sequence >= unread) {
          InputReplayAccess::set_next_sequence(loop, *id, cursor.next_sequence);
        }
      }
    };

    // Repeats one of the replayed program's live drains, splitting sub-drains
    // where a latest-only watcher takes again or a sequence watcher reaches
    // `cap`, and folding immediately following woken drains that belong purely
    // to later watchers of the same live pass.
    const auto run_drain = [&](std::uint64_t drain) {
      const RecordedDrain& live = drains[drain - 1];
      fed_drains = drain - 1;
      fire(MonotonicTime::max(), /*inclusive=*/true);
      if (live.follows && after_drain && live.instant > loop_now() &&
          loop.next_deadline() <= loop_now()) {
        loop.advance_until(live.instant);
      } else {
        reach(live.instant);
      }
      apply_cursors(live);

      struct Taken {
        std::uint16_t id{0};
        std::uint32_t topic{0};
        std::size_t count{0};
      };
      std::vector<std::size_t> ends;
      std::vector<Taken> taken;
      for (const RecordedReceipt& receipt : live.receipts) {
        const std::optional<std::uint16_t> id =
            watcher_of(receipt.topic, receipt.watcher);
        if (!id) {
          continue;
        }
        auto entry = std::find_if(taken.begin(), taken.end(),
                                  [&](const Taken& t) { return t.id == *id; });
        if (entry != taken.end() &&
            (loop.latest_only(*id) || (cap != 0 && entry->count >= cap))) {
          ends.push_back(receipt.position);
          taken.clear();
          entry = taken.end();
        }
        if (entry == taken.end()) {
          taken.push_back({*id, receipt.topic, 1});
        } else {
          ++entry->count;
        }
      }

      std::size_t last = msg_index;
      while (last < messages.size() && messages[last].drain == drain) {
        ++last;
      }
      const bool woken = !live.timer_pass;
      std::size_t next_end = 0;
      for (; msg_index < last; ++msg_index) {
        const RecordedMessage& part = messages[msg_index];
        if (channels[part.topic] == nullptr) {
          continue;
        }
        for (; next_end < ends.size() && part.position >= ends[next_end];
             ++next_end) {
          loop.drain_now(woken);
        }
        publish(part);
      }
      for (; next_end < ends.size(); ++next_end) {
        loop.drain_now(woken);
      }

      std::uint64_t consumed = drain;
      const auto has_capped_backlog = [&] {
        if (!woken || cap == 0) {
          return false;
        }
        for (const Taken& t : taken) {
          if (loop.latest_only(t.id) || t.count < cap) {
            continue;
          }
          const SimulatedChannel& channel = *channels[t.topic];
          const std::uint64_t first_unread =
              std::max(InputReplayAccess::next_sequence(loop, t.id),
                       channel.oldest_sequence());
          if (channel.next_sequence() > first_unread &&
              channel.next_sequence() - first_unread > cap) {
            return true;
          }
        }
        return false;
      };
      if (has_capped_backlog()) {
        std::uint16_t max_watcher = 0;
        for (const Taken& t : taken) {
          max_watcher = std::max(max_watcher, t.id);
        }
        while (consumed < drains.size()) {
          const RecordedDrain& after = drains[consumed];
          if (!after.follows || after.timer_pass || after.instant > end ||
              after.receipts.empty()) {
            break;
          }
          // Skip unsubscribed other-node messages (drain == 0, no channel)
          // while still stopping before any genuinely fed drain == 0 message.
          std::size_t scan = msg_index;
          while (scan < messages.size() && messages[scan].drain == 0 &&
                 channels[messages[scan].topic] == nullptr &&
                 messages[scan].delivered <= after.instant) {
            ++scan;
          }
          if (scan < messages.size() && messages[scan].drain == 0 &&
              messages[scan].delivered <= after.instant) {
            break;
          }
          bool fits = true;
          std::uint16_t prev_id = max_watcher;
          std::size_t run_count = 0;
          bool saw_any = false;
          for (const RecordedReceipt& receipt : after.receipts) {
            const std::optional<std::uint16_t> id =
                watcher_of(receipt.topic, receipt.watcher);
            if (!id) {
              continue;
            }
            saw_any = true;
            if (*id <= max_watcher || *id < prev_id) {
              fits = false;
              break;
            }
            if (*id == prev_id) {
              ++run_count;
              if (loop.latest_only(*id) || run_count > cap) {
                fits = false;
                break;
              }
            } else {
              prev_id = *id;
              run_count = 1;
            }
          }
          if (!fits || !saw_any) {
            break;
          }
          ++consumed;
          msg_index = scan;
          if (after.instant > loop_now()) {
            loop.advance_until(after.instant);
          }
          apply_cursors(after);
          while (msg_index < messages.size() &&
                 messages[msg_index].drain == consumed) {
            const RecordedMessage& part = messages[msg_index++];
            if (channels[part.topic] != nullptr) {
              publish(part);
            }
          }
          max_watcher = prev_id;
        }
      }

      loop.drain_now(woken);
      const auto settled = [&] {
        for (std::uint64_t d = drain; d <= consumed; ++d) {
          for (const RecordedReceipt& receipt : drains[d - 1].receipts) {
            const std::optional<std::uint16_t> id =
                watcher_of(receipt.topic, receipt.watcher);
            if (id && InputReplayAccess::next_sequence(loop, *id) <=
                          receipt.sequence) {
              return false;
            }
          }
        }
        return true;
      };
      std::size_t receipt_budget = 0;
      for (std::uint64_t d = drain; d <= consumed; ++d) {
        receipt_budget += drains[d - 1].receipts.size();
      }
      for (std::size_t pass = 0; pass < receipt_budget && !settled(); ++pass) {
        loop.drain_now(woken);
      }
      fed_drains = consumed;
      next_drain = consumed + 1;
      after_drain = true;
    };

    const auto run_drains_before = [&](std::uint64_t drain,
                                       MonotonicTime until) {
      while (next_drain < drain && drains[next_drain - 1].instant < until) {
        run_drain(next_drain);
      }
    };

    while (msg_index < messages.size()) {
      const RecordedMessage& message = messages[msg_index];
      if (message.delivered > end) {
        break;
      }
      if (message.drain == 0) {
        if (channels[message.topic] == nullptr) {
          ++msg_index;
          continue;
        }
        run_drains_before(drains.size() + 1, message.delivered);
        fire(message.delivered, /*inclusive=*/false);
        reach(message.delivered);
        publish(message);
        after_drain = false;
        ++msg_index;
        continue;
      }
      const std::uint64_t target_drain = message.drain;
      run_drains_before(target_drain, MonotonicTime::max());
      if (next_drain <= target_drain) {
        run_drain(target_drain);
      }
    }
    run_drains_before(drains.size() + 1,
                      end == MonotonicTime::max() ? end : end + Duration{1});
    fire(end, /*inclusive=*/true);
    loop.run_until(end);
  } else {
    loop.run_until(end);
  }
  loop.finish();
  return report;
}

}  // namespace talos::event::detail
