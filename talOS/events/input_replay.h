#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/events/recorder.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"
#include "talOS/schema/identity.h"

// Input replay: drive a program that was not in a recorded session (or a
// changed version of one that was) from the topics that session logged.
//
// ReplayEventLoop re-runs a program against its own log and fails at the
// first difference. This is the other question -- "what would this program
// have done in that match?" -- so nothing is compared: the program runs on a
// SimulatedEventLoop on the recorded clock, every recorded message on a topic
// it watches is published at its recorded publish time, and whatever it
// sends is its own new output. A program that was in the session (its logs
// carry its process name) runs on its own recorded timeline: its loop's
// origin and run start, so its timers fire at the recorded deadlines, and it
// is handed what it received live, at the drains it received it in, which
// run with its firings in the order its logs recorded them.
namespace talos::event {

namespace detail {
// The simulated topic's and loop's private hooks input replay feeds a
// program its recorded sequences and drop counts with
// (SimulatedChannel::skip_to, SimulatedEventLoop::next_sequence and
// set_next_sequence), and makes a late firing count the periods it missed
// live with (SimulatedEventLoop::run_timers_found_at); their comments say
// what misuse breaks. Only
// //talOS/events:input_replay, which is not public, declares it, so neither
// robot code nor testing::Sim reaches them.
struct InputReplayAccess {
  static void skip_to(SimulatedChannel& channel, std::uint64_t sequence) {
    channel.skip_to(sequence);
  }
  template <RecorderPolicy Recorder>
  static std::uint64_t next_sequence(const SimulatedEventLoop<Recorder>& loop,
                                     std::uint16_t id) {
    return loop.next_sequence(id);
  }
  template <RecorderPolicy Recorder>
  static void set_next_sequence(SimulatedEventLoop<Recorder>& loop,
                                std::uint16_t id, std::uint64_t sequence) {
    loop.set_next_sequence(id, sequence);
  }
  template <RecorderPolicy Recorder>
  static bool run_timers_found_at(SimulatedEventLoop<Recorder>& loop,
                                  std::uint16_t id, MonotonicTime found) {
    return loop.run_timers_found_at(id, found);
  }
};
}  // namespace detail

// Options controlling RecordedSession and ReplayInputs.
struct InputReplayOptions {
  // Replay logs capped by [robot] log_max_bytes (`<log>.capped` or manifest
  // `log_capped`) from the start of the kept window instead of refusing them,
  // printing a warning to stderr naming the capped log(s) and noting that
  // pre-window history was lost. Uncapped `log_gap`, `recorder_failed`,
  // incomplete headers, missing non-head segments, and unbounded damage are
  // still refused.
  bool allow_capped{false};
};

// A topic as a session's logs recorded it.
struct RecordedTopic {
  std::string name;
  std::uint32_t message_bytes{0};
  schema::Identity schema;
  // Whose log its messages come from: the replayed program's own when it
  // watched the topic live, else its writer's when the writer logged it,
  // otherwise the first reader's that did.
  std::string recorded_by;
  std::size_t message_count{0};
  // The earliest loss in a log this topic is fed from, and that log; empty
  // when none lost records. A loss is a GAP record, from its
  // LogGap::start_ns, or a damaged stretch (records lost between intact
  // ones), from the earliest time a record of this topic lost there could
  // be fed at: for a writer's sends, the now_ns of the last intact record
  // before the stretch (a send is fed at its publication time, its record's
  // now_ns, and now_ns never decreases along a log); for a reader's
  // receipts, the publication time of its last intact receipt of the topic
  // (a watcher receives in sequence order); both counted along the log
  // across its segments (a later segment starts from the one before it,
  // when read). Where nothing bounds it, the log is refused instead (below).
  // A writer's or non-replayed reader's damaged stretch costs nothing where
  // the session's logs hold every message of the topic whose sequence lies
  // between its intact records around the stretch (from 0 when none precedes
  // it; closing on the next intact accepted send or receipt in the same file
  // or a contiguous later segment). For any topic the replayed program did not
  // watch live, when at least one writer log exists, every writer log of that
  // topic is intact and exited (no cap/hard/segment refusal, no GAP, no
  // unrecovered damage on that topic, not truncated, and its run reached EXIT),
  // and the session holds every sequence from 0 through the maximum recorded
  // sequence, reader-only caps, marks, gaps and damage are ignored for that
  // topic (still applied to run_start and topics the replayed program watched
  // live).
  std::optional<MonotonicTime> first_gap;
  std::string first_gap_log;
  // Where that loss is a damaged stretch: its byte offset in first_gap_log.
  std::optional<std::uint64_t> first_gap_damage_offset;
  // The first log (in log_paths() order) this topic is fed from that input
  // replay refuses, and why, naming the sign it found: the log's
  // `<log>.capped` marker, the session manifest's `log_capped`, its
  // `log_gap` or `recorder_failed` for a run's log without its EXIT record,
  // a missing or incomplete-header segment (including a missing first segment
  // without a marker when a later numbered segment remains or the unnumbered
  // active file's first intact record has dispatch_index > 1, not an
  // unnumbered-only file starting at dispatch_index <= 1 or a
  // dispatch_index == 0 bridge log; and a segment missing before the
  // unnumbered active file whose boundary jumps in dispatch_index (> prev + 1)
  // or accepted-SEND sequence (> prev + 1) for a sender present on both
  // sides), or a damaged
  // stretch (its byte offset) before which no receipt bounds the topic's lost
  // records (the replayed program's own receipts, fed with their drains,
  // whose event times need not follow the log's order; a reader's topic
  // with no intact receipt before it, unless an intact receipt of it
  // follows the stretch in its file and the session's logs hold every
  // message of the topic before that receipt's sequence). Empty when none.
  std::string refused_log;
  std::string refused_reason;
  // The first byte-capped log (in log_paths() order) this topic is fed from
  // (`<log>.capped` marker or manifest `log_capped`), and why. Refused unless
  // InputReplayOptions::allow_capped is set. Empty when none.
  std::string capped_log;
  std::string capped_reason;
  // Distinct capped base logs feeding this topic, in log_paths() order.
  std::vector<std::string> capped_logs;
};

struct RecordedMessage {
  // The producer's publish time, not a reader's receipt; for the replayed
  // program's own receipt no later than `delivered`.
  MonotonicTime time;
  // When the replayed program is to see it: `time`, or for its own receipt
  // the instant its live drain is repeated at (RecordedSession).
  MonotonicTime delivered;
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  std::uint64_t sequence{0};
  std::size_t offset{0};  // of its payload in the session's byte store
  // For the replayed program's own receipt, its live drain, counted from 1
  // along its runs; 0 for a message fed at its publication time.
  std::uint64_t drain{0};
  // For the replayed program's own receipt, where it goes out in its drain:
  // its first receipt's place among the program's recorded dispatches, or
  // that of a later message of its topic received before it; 0 for a
  // message fed at its publication time.
  std::size_t position{0};
};

// Where one of the replayed program's watchers stood live before its first
// receipt in a drain: that receipt's sequence less its dropped count.
struct RecordedCursor {
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  // Which of the program's watchers of the topic, in registration order.
  std::uint16_t watcher{0};
  std::uint64_t next_sequence{0};
};

// One receipt of one of the replayed program's watchers in a drain. Every
// readable .tlog version (7 and 8) records each receipt as its own MESSAGE
// record naming its watcher (source id), sequence and dropped count (aux),
// so the receipts of two watchers of one topic that took different messages
// in one drain are told apart.
struct RecordedReceipt {
  std::uint32_t topic{0};  // index into RecordedSession::topics()
  // Which of the program's watchers of the topic, in registration order.
  std::uint16_t watcher{0};
  std::uint64_t sequence{0};
  // Its place among the program's recorded dispatches, counted as
  // RecordedMessage::position is.
  std::size_t position{0};
};

// One of the replayed program's own live drains (RecordedMessage::drain
// counts them from 1), as ReplayInputs repeats it.
struct RecordedDrain {
  // When it runs: its live time, but never before the drain or firing
  // recorded before it, nor after the firing recorded after it.
  MonotonicTime instant;
  // Whether it was a timer pass's: stamped with the deadline of the firing
  // recorded next, as the replayed drain then stamps it.
  bool timer_pass{false};
  // Whether the live loop ran it right after the drain before it in
  // drains(), in one run, with no firing or other drain between: the drain
  // a live loop makes at once after one that stopped at the cap, or that
  // left a watcher a message out (a latest-value watcher took a later one).
  bool follows{false};
  // Each watcher with a receipt in it, where it stood live.
  std::vector<RecordedCursor> cursors;
  // Every receipt in it, in recorded order.
  std::vector<RecordedReceipt> receipts;
};

// A timer firing in the replayed program's own logs, after its first
// `drains_before` live drains (RecordedMessage::drain) and before the next.
struct RecordedFiring {
  MonotonicTime deadline;
  std::uint16_t timer{0};  // its source id
  std::uint64_t drains_before{0};
  // The last deadline it coalesced: `deadline` plus its cycles (the
  // record's Context::sequence) less one times the timer's period as its
  // log last armed it (its manifest's, or its last ARM_TIMER's), saturated;
  // `deadline` for a firing on time. The live loop found it due no earlier,
  // and before the next deadline, so a loop that finds it due there counts
  // the same cycles.
  MonotonicTime coalesced_through;
};

// Every message one session's logs recorded, by topic.
//
// A topic the replayed program watched live is fed from its own logs'
// receipts alone: what it saw, in the drains that delivered it, which
// ReplayInputs repeats in the recorded order of the program's dispatches
// (firings() holds its timer firings). A drain is a stretch of receipts
// (a second watcher's receipt of a message included) with one event time
// (and, unless it is a timer pass's deadline, the prompt receipts just
// before them that were dispatched at or after that time, which carry
// their publication times instead; a prompt receipt moves none)
// whose source ids never go down, between firings, delivered at that event
// time, but never before the drain or firing
// recorded before it, nor after the firing recorded after it: the
// realtime loop stamps a woken drain when it saw the wake, later than a
// prompt message's publication time it stamps that message with, and a
// wake can run after a deadline passed, before that timer. A message is fed
// once, in the drain of its first receipt, in recorded order (position),
// except that a topic's messages go out in sequence order: one a
// latest-value watcher skipped goes out with the later message it took. A
// drain holds each of its receipts, by watcher (drains()), so ReplayInputs
// splits it by what each watcher took there. A
// receipt keeps the publish time the transport stamped unless that is after
// its drain's instant, as when it was published during a wake-up latency
// past a deadline: it is then published at that instant.
//
// Every other topic is fed from all logs: a message's time is its producer's
// publish time, preserved in both SEND and MESSAGE records even when only a
// delayed reader logged it (a send recorded before its loop's first
// dispatch, with no clock, at its log's origin, the transport's stamp), and
// one message seen in several logs is kept once, by topic and transport
// sequence.
//
// A log with a GAP record (log/format.h), or a damaged stretch (records lost
// between intact ones, log::LogDamage::spans), lost records there: each
// topic notes the earliest such loss in a log it is fed from (first_gap),
// which is where ReplayInputs ends a run that feeds it, except a reader's
// stretch whose lost receipts the session's other logs all hold (first_gap
// says how). When the replayed
// program's own log has a loss before any timer firing, run_start() comes
// from the first firing after it, never before the loss's start less that
// timer's offset: no replayed timer then fires before it, as none did live.
//
// A log may also have lost records nothing in it marks: one the byte cap
// cost records (`<log>.capped`, log::CappedMarkerPath, beside the log a
// `<stem>.segment<k>.tlog` belongs to, or the session manifest's
// `log_capped` for its member: its oldest segment deleted, which may have
// held a GAP record, or capture stopped at the cap), and a run's log without
// its EXIT record that the manifest marks in `gap_logs` or
// `recorder_failed_logs` (or, for legacy manifests without those arrays, any
// run of a member marked `log_gap` or `recorder_failed`), whose gap that run's
// end may have cut short before its GAP record was written, or whose recorder
// failed (a disk error ends capture with no GAP record). A run's
// log with its EXIT holds a GAP record for every gap (LogWriter::gaps) and
// is judged by them. Each topic notes the first such log it is fed from
// (refused_log), which ReplayInputs refuses, as it does a damaged stretch
// that nothing bounds. The replayed program's run start is read from its
// first run's log: one whose first segment was not read (the byte cap
// deleted it, or its header is incomplete) may have lost the firing it is
// read from, as may one with a segment missing or unread before its first
// firing read, and ReplayInputs refuses it (run_start_refused_log), fed
// topic or not. The manifest is
// `manifest.json` in the directory holding the logs
// (talOS/launcher/README.md, "Session manifest"), used when its session_id
// is the logs'; it names a member's logs by the paths they were recorded at
// (`nodes[].log_paths`, `nodes[].gap_logs`, `nodes[].recorder_failed_logs`),
// matched here by file name, so a session read from another directory still
// matches. Logs with no such
// manifest beside them (a directory outside a launcher session, another
// session's manifest) are judged by their `.capped` markers and segment
// continuity alone.
class RecordedSession {
 public:
  // `path` is a session directory (every *.tlog in it, restarts included)
  // or one log: any file of a log the byte cap rotated reads every kept
  // file of it (log::LogSegmentFiles), as a directory does; `replayed` is the
  // process name of the program to be replayed, or empty for none. Throws
  // std::runtime_error on an unreadable log, on logs from two sessions, on a
  // topic the logs record with two schemas, and on a manifest.json beside them
  // that is not JSON; throws ReplayError if two records share `(topic,
  // sequence)` with differing publish times or payloads, if a single log
  // observes a non-monotonic sequence on a topic, or if a run of `replayed`
  // receives a topic's sequence no higher than an earlier run of it did
  // (e.g. a segment re-created outside a launcher session restarting at 0),
  // naming that run's log. A log's damaged records are
  // skipped (log::LogReader) and mark a loss or a refusal (above); what was
  // skipped is printed to stderr as a warning naming the file and byte
  // offsets.
  explicit RecordedSession(const std::string& path,
                           std::string_view replayed = {},
                           InputReplayOptions options = {});

  bool allow_capped() const { return allow_capped_; }
  const std::vector<std::string>& log_paths() const { return log_paths_; }
  std::uint64_t session_id() const { return session_id_; }

  // The earliest log origin, and the latest time any log recorded.
  MonotonicTime start() const { return start_; }
  MonotonicTime end() const { return end_; }

  // Where the replayed program's loop starts (SimulatedEventLoop::Options):
  // its first recorded run's loop origin, and the instant that run's loop
  // began running, which its construction put after the origin (the first
  // timer firing's deadline minus its manifest offset, in whichever segment
  // of that run's log holds it; when it armed a timer and fired none that
  // gives it, the now of its first dispatch, at or after the live run start,
  // so no timer armed before the run fires up to that run's last record, as
  // none did live; a restarted program replays as one run; the origin when it
  // had no timer).
  // For a program the session did not log, start() for both.
  // Where the replay ends: the latest time the program's own logs recorded
  // (its exit), or end(). For a single-run log whose own records have no GAP,
  // damaged stretch, or broken segment carry, this is clamped to one
  // nanosecond before the earliest armed timer deadline strictly after the
  // last recorded TIMER or MESSAGE dispatch's event_time (or any armed
  // deadline when none ran), avoiding a fabricated firing on a late EXIT or an
  // offset-0 timer whose only dispatch record is its EXIT. Two cases remain
  // unclamped: (1) a timer armed via ARM_TIMER relative to live now()
  // (E + latency) whose replay deadline (E + P) falls before a live EXIT in
  // [E + P, E + latency + P), and (2) a timer that came due between the
  // realtime loop's timer pass and a following backlog drain whose handler
  // called exit() (its deadline precedes that drain's event_time).
  MonotonicTime loop_start() const { return loop_start_; }
  MonotonicTime run_start() const { return run_start_; }
  MonotonicTime loop_end() const { return loop_end_; }

  // When the replayed program's first run's log arms a timer: the first
  // file of it read, when that is not its first segment
  // (log::LogSegmentPath(log, 0); a rotated log keeps its later ones) nor an
  // unrotated single file whose first intact record before any loss has
  // dispatch_index <= 1 (a lone unnumbered file starting at
  // dispatch_index > 1 is refused as missing segment 0, whereas one starting
  // at dispatch_index <= 1 cannot be told from an unrotated log without a
  // format change), and why, naming the sign: that segment's incomplete
  // header, the log's `<log>.capped` marker, the session manifest's
  // `log_capped`, or else only that the segment is gone; or the first file
  // read that does not continue the segment before it (one between them
  // missing or unread, including a missing segment before the unnumbered
  // active file detected by a dispatch_index > prev + 1 or repeated-sender
  // accepted-SEND sequence > prev + 1 jump) while no firing was read before
  // it. The run start's firing may have been in the segment not read; a later
  // one's first firing may be whole periods later, so ReplayInputs refuses the
  // log, whatever it feeds. With no firing that gives the run start, also the
  // first file read when the log holds no record of its run (nothing gives its
  // start or its end) or a GAP record or damaged stretch (which may hold its
  // firings). Empty when none.
  const std::string& run_start_refused_log() const {
    return run_start_refused_log_;
  }
  const std::string& run_start_refused_reason() const {
    return run_start_refused_reason_;
  }
  // Set when the replayed program's first run's log arms a timer and its first
  // segment was rotated out by the byte cap (`<log>.capped` or manifest
  // `log_capped`), with no other run-start refusal. Refused unless
  // InputReplayOptions::allow_capped is set.
  const std::string& run_start_capped_log() const {
    return run_start_capped_log_;
  }
  const std::string& run_start_capped_base_log() const {
    return run_start_capped_base_log_;
  }
  const std::string& run_start_capped_reason() const {
    return run_start_capped_reason_;
  }

  const std::vector<RecordedTopic>& topics() const { return topics_; }
  // The topic called `name`, or null when no log recorded it.
  const RecordedTopic* find(std::string_view name) const;

  // In feed order: delivered, then drain, then position, then time, then
  // topic name, then sequence.
  const std::vector<RecordedMessage>& messages() const { return messages_; }
  // The replayed program's own timer firings, in its logs' order (its runs
  // oldest first); empty for a program the session did not log.
  const std::vector<RecordedFiring>& firings() const { return firings_; }
  // The replayed program's own live drains, in its logs' order, each
  // RecordedMessage::drain's at [drain - 1], one whose every message goes
  // out with an earlier drain (a watcher taking what another took first)
  // too.
  const std::vector<RecordedDrain>& drains() const { return drains_; }
  std::span<const std::byte> payload(const RecordedMessage& message) const {
    return {bytes_.data() + message.offset,
            topics_[message.topic].message_bytes};
  }

 private:
  bool allow_capped_{false};
  std::vector<std::string> log_paths_;
  std::uint64_t session_id_{0};
  MonotonicTime start_;
  MonotonicTime end_;
  MonotonicTime loop_start_;
  MonotonicTime run_start_;
  MonotonicTime loop_end_;
  std::string run_start_refused_log_;
  std::string run_start_refused_reason_;
  std::string run_start_capped_log_;
  std::string run_start_capped_base_log_;
  std::string run_start_capped_reason_;
  std::vector<RecordedTopic> topics_;
  std::vector<RecordedMessage> messages_;
  std::vector<RecordedFiring> firings_;
  std::vector<RecordedDrain> drains_;
  std::vector<std::byte> bytes_;
};

struct InputReplayReport {
  struct Fed {
    std::string topic;
    std::string recorded_by;
    std::size_t messages{0};
  };
  // Topics the program watches that the session recorded, in registration
  // order, with how many messages each was fed.
  std::vector<Fed> fed;
  // Topics the program watches that no log recorded: nothing arrives on
  // them, as if their writer had never run.
  std::vector<std::string> unrecorded;
  // Distinct capped base logs replayed from their kept window under
  // InputReplayOptions::allow_capped. Empty when none were capped.
  std::vector<std::string> capped_logs;
  struct Gap {
    std::string topic;
    std::string log;
    MonotonicTime at;
    // Set when the loss is a damaged stretch, not a GAP record: its byte
    // offset in `log`.
    std::optional<std::uint64_t> damage_offset;
  };
  // Set when the run ended before a loss (a gap or damage) in a log it was
  // fed from.
  std::optional<Gap> stopped_at_gap;
  // The program's own recorded firings (RecordedSession::firings) the
  // replayed loop could not make where they were recorded: their timer was
  // not due at the recorded deadline (the program arms it otherwise now),
  // so the dispatches around them do not run in their recorded order. An
  // undamaged log of an unchanged program has them too: a restarted
  // program's later runs keep its first run's phase, and a timer a handler
  // arms relative to its now() fires a dispatch latency early.
  std::size_t unmade_firings{0};
  // The first of them, in recorded order; set when unmade_firings is not 0.
  std::optional<RecordedFiring> first_unmade_firing;
};

// The topic `registration` (a watcher of the program) reads, matched against
// what the session recorded: null when nothing was recorded, the recorded
// topic when the schemas agree. Throws ReplayError naming both types when
// they do not.
const RecordedTopic* MatchRecordedTopic(const RecordedSession& session,
                                        const Registration& registration);

// Prints a warning to stderr naming each capped log replayed under
// InputReplayOptions::allow_capped and noting the lost pre-window history.
void WarnCappedReplay(const std::vector<std::string>& capped_logs);

// Runs `loop` to session.loop_end(), publishing every recorded message on a
// topic the program watches with its recorded publish time, just before the
// first drain at or after its `delivered` time, which delivers it; the
// program's own receipts drain by drain (RecordedMessage::drain) and its
// recorded firings (RecordedSession::firings) in their recorded order, each
// firing once, counting the periods it missed live as if found due at its
// RecordedFiring::coalesced_through (run_timers_found_at), each drain
// (RecordedSession::drains) by SimulatedEventLoop::drain_now, stamped
// as a timer pass or as a wake as the live drain was, each receipt at its
// recorded sequence (SimulatedChannel::skip_to) and each watcher that has
// read all that went out starting the drain where it stood live
// (RecordedDrain::cursors, SimulatedEventLoop::set_next_sequence), so it
// counts the messages it skipped as it did live, and each drain split over
// drains at its instant by its receipts (RecordedDrain::receipts), so each
// watcher, of a topic watched twice too, takes there what it took live. It
// never
// feeds across a loss: when a topic it feeds has a first_gap at or before
// loop_end(), the run ends one nanosecond before the earliest such loss (the
// first fed topic's on a tie), feeding nothing delivered at or after it, and
// the report's stopped_at_gap names it. A topic
// the program sends itself is its own output and is not fed. `loop` must
// have finished registration, not have run, and start at
// session.loop_start() with its run starting at session.run_start()
// (SimulatedEventLoop::Options::start, run_start). Finishes the loop, which
// closes its recorder's log. Throws ReplayError before running on a schema
// mismatch, on a topic it would feed from a refused log (refused_log, or
// capped_log unless allow_capped is set), naming the log, the sign and the
// topic, and on a run start read from a refused log (run_start_refused_log, or
// run_start_capped_log unless allow_capped is set), naming the log and the
// sign. When allow_capped is true (on `session` or `options`) and any fed topic
// or the timed run start uses a capped log, prints a warning to stderr listing
// those capped logs and runs from the start of the kept window.
template <RecorderPolicy Recorder>
InputReplayReport ReplayInputs(SimulatedEventLoop<Recorder>& loop,
                               SimulationEnvironment& environment,
                               const RecordedSession& session,
                               InputReplayOptions options = {}) {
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
      for (const std::string& log : topic->capped_logs) note_capped(log);
    }
    const auto index =
        static_cast<std::size_t>(topic - session.topics().data());
    watchers[index].push_back(registration.id);
    if (channels[index] != nullptr) continue;  // watched twice
    channels[index] = &environment.channel(
        registration.name, registration.message_bytes, registration.schema);
    fed_index[index] = report.fed.size();
    report.fed.push_back({topic->name, topic->recorded_by, 0});
    // The earliest gap among the fed topics' logs, the first fed topic's on
    // a tie, ends the run, unless the run ends before it anyway.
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
  // Nothing at or past the gap is fed or run: the run ends one nanosecond
  // before it, so no drain there runs.
  const bool gap_at_min = report.stopped_at_gap.has_value() &&
                          report.stopped_at_gap->at == MonotonicTime::min();
  const MonotonicTime end =
      report.stopped_at_gap.has_value()
          ? (report.stopped_at_gap->at > MonotonicTime::min()
                 ? report.stopped_at_gap->at - Duration{1}
                 : MonotonicTime::min())
          : session.loop_end();

  if (!gap_at_min && end >= session.run_start()) {
    // Starts the run and runs nothing: what is due from the run start on
    // waits for the steps below.
    if (session.run_start() > MonotonicTime::min()) {
      loop.run_until(session.run_start() - Duration{1});
    }
    const std::vector<RecordedMessage>& messages = session.messages();
    const std::vector<RecordedFiring>& firings = session.firings();
    std::size_t next_firing = 0;
    std::uint64_t fed_drains = 0;
    // Everything due before `at` happens first; then the clock stands at
    // it, so the drain there, a timer's or a wake's, is the first to see
    // what goes out now. Every message of one instant goes out before that
    // drain runs.
    const auto reach = [&](MonotonicTime at) {
      if (at > loop.monotonic_now()) {
        loop.run_until(at - Duration{1});
        if (loop.monotonic_now() < at) loop.advance_until(at);
      }
    };
    // The program's recorded firings after the drains fed so far, before
    // `until` (through it when `inclusive`), each where it was recorded:
    // its timer runs, after the timers due before it, once, counting the
    // periods it missed as the live loop that found it due at its last
    // coalesced deadline did, its next deadline on its phase after them.
    const auto fire = [&](MonotonicTime until, bool inclusive) {
      for (; next_firing < firings.size(); ++next_firing) {
        const RecordedFiring& firing = firings[next_firing];
        if (firing.drains_before > fed_drains || firing.deadline > end ||
            firing.deadline > until ||
            (!inclusive && firing.deadline == until)) {
          break;
        }
        reach(firing.deadline);
        if (!detail::InputReplayAccess::run_timers_found_at(
                loop, firing.timer,
                std::max(loop.monotonic_now(), firing.coalesced_through)) &&
            report.unmade_firings++ == 0) {
          report.first_unmade_firing = firing;
        }
      }
    };
    // The program's own receipt goes out at the sequence its writer gave it
    // live.
    const auto publish = [&](const RecordedMessage& message) {
      SimulatedChannel& channel = *channels[message.topic];
      if (message.drain != 0) {
        detail::InputReplayAccess::skip_to(channel, message.sequence);
      }
      channel.publish(session.payload(message), message.time);
      ++report.fed[fed_index[message.topic]].messages;
    };
    const std::vector<RecordedDrain>& drains = session.drains();
    const std::size_t cap = loop.max_messages_per_tick();
    // The program's watcher of a fed topic that a drain's record names, or
    // none when the program has no such watcher.
    const auto watcher_of =
        [&](std::uint32_t topic,
            std::uint16_t watcher) -> std::optional<std::uint16_t> {
      if (channels[topic] == nullptr || watcher >= watchers[topic].size()) {
        return std::nullopt;
      }
      return watchers[topic][watcher];
    };
    // Whether the last step was one of the program's own drains.
    bool after_drain = false;
    // The next of the program's own drains to run, from 1, and the next
    // message in `messages`.
    std::uint64_t next_drain = 1;
    std::size_t msg_index = 0;
    const auto apply_cursors = [&](const RecordedDrain& d) {
      // Each watcher that has read all that went out starts where it stood
      // live, so it counts what it skipped as it did live.
      for (const RecordedCursor& cursor : d.cursors) {
        const std::optional<std::uint16_t> id =
            watcher_of(cursor.topic, cursor.watcher);
        if (!id) continue;
        const std::uint64_t unread =
            detail::InputReplayAccess::next_sequence(loop, *id);
        if (unread == channels[cursor.topic]->next_sequence() &&
            cursor.next_sequence >= unread) {
          detail::InputReplayAccess::set_next_sequence(loop, *id,
                                                       cursor.next_sequence);
        }
      }
    };
    // One of the program's own live drains, after the firings recorded before
    // it, its messages going out in its recorded order
    // (RecordedMessage::position). Live drains at one time whose source ids do
    // not go down between them (a timer pass's repeated drains past the cap, or
    // a latest value taken again) are one here, so it is split over drains at
    // its instant by its receipts (RecordedDrain::receipts), as the replayed
    // loop takes them: a drain ends before a watcher's receipt that a
    // latest-value watcher would take again, or that a sequence watcher would
    // take past max_messages_per_tick. Every message goes out before the drain
    // that holds the first receipt of it or of a later message of its topic, so
    // where two watchers of a topic took different messages in one drain (a
    // latest-value watcher a later one than a sequence watcher stopped at the
    // cap), each takes there what it took live, and the sequence watcher the
    // rest in the drains after. When a woken drain's final sub-drain stops a
    // sequence watcher at `cap` with unread messages still in its channel, a
    // following woken drain (`follows`) whose receipts belong only to later
    // watchers (a second prompt watcher whose message was published after the
    // earlier drain's time, or during the follow-up drain itself) had to run in
    // that same live drain pass (otherwise the earlier watcher would have
    // drained its backlog first), so it is folded into this final sub-drain
    // before `drain_now`. The loop drains again while a watcher has yet to take
    // a message it received there (the replayed program no longer reading it as
    // live). A drain the live loop made at once after the one before it
    // (RecordedDrain::follows), which left a watcher a message out, runs at its
    // instant with nothing between: the replayed loop, whose dispatches take no
    // time, would otherwise drain that message itself at the earlier instant,
    // before this drain's messages are out. Each drain is stamped as a timer
    // pass stamps when the live drain was one (RecordedDrain::timer_pass), else
    // as a wake.
    const auto run_drain = [&](std::uint64_t drain) {
      const RecordedDrain& live = drains[drain - 1];
      fed_drains = drain - 1;
      fire(MonotonicTime::max(), /*inclusive=*/true);
      if (live.follows && after_drain && live.instant > loop.monotonic_now() &&
          loop.next_deadline() <= loop.monotonic_now()) {
        loop.advance_until(live.instant);
      } else {
        reach(live.instant);
      }
      apply_cursors(live);
      // Where the replayed loop's drains end: the positions of the receipts
      // each starts with after the first, and the counts of the final
      // sub-drain.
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
        if (!id) continue;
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
      while (last < messages.size() && messages[last].drain == drain) ++last;
      const bool woken = !live.timer_pass;
      std::size_t next_end = 0;
      for (; msg_index < last; ++msg_index) {
        const RecordedMessage& part = messages[msg_index];
        if (channels[part.topic] == nullptr) continue;
        for (; next_end < ends.size() && part.position >= ends[next_end];
             ++next_end) {
          loop.drain_now(woken);
        }
        publish(part);
      }
      for (; next_end < ends.size(); ++next_end) loop.drain_now(woken);
      std::uint64_t consumed = drain;
      const auto has_capped_backlog = [&] {
        if (!woken || cap == 0) return false;
        for (const Taken& t : taken) {
          if (loop.latest_only(t.id) || t.count < cap) continue;
          const SimulatedChannel& channel = *channels[t.topic];
          const std::uint64_t first_unread =
              std::max(detail::InputReplayAccess::next_sequence(loop, t.id),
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
        for (const Taken& t : taken) max_watcher = std::max(max_watcher, t.id);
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
            if (!id) continue;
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
          if (!fits || !saw_any) break;
          ++consumed;
          msg_index = scan;
          if (after.instant > loop.monotonic_now()) {
            loop.advance_until(after.instant);
          }
          apply_cursors(after);
          while (msg_index < messages.size() &&
                 messages[msg_index].drain == consumed) {
            const RecordedMessage& part = messages[msg_index++];
            if (channels[part.topic] != nullptr) publish(part);
          }
          max_watcher = prev_id;
        }
      }
      loop.drain_now(woken);
      // Whether every watcher has taken every message it received here.
      const auto settled = [&] {
        for (std::uint64_t d = drain; d <= consumed; ++d) {
          for (const RecordedReceipt& receipt : drains[d - 1].receipts) {
            const std::optional<std::uint16_t> id =
                watcher_of(receipt.topic, receipt.watcher);
            if (id && detail::InputReplayAccess::next_sequence(loop, *id) <=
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
      // Each drain that does not settle takes at least one of them.
      for (std::size_t pass = 0; pass < receipt_budget && !settled(); ++pass) {
        loop.drain_now(woken);
      }
      fed_drains = consumed;
      next_drain = consumed + 1;
      after_drain = true;
    };
    // One whose every message went out with an earlier one has none of its own:
    // it runs in its place, before the next drain or a message fed at a later
    // time.
    const auto run_drains_before = [&](std::uint64_t drain,
                                       MonotonicTime until) {
      while (next_drain < drain && drains[next_drain - 1].instant < until) {
        run_drain(next_drain);
      }
    };
    while (msg_index < messages.size()) {
      const RecordedMessage& message = messages[msg_index];
      if (message.delivered > end) break;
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
    // Nothing in [run_start, end] (e.g. an offset-0 timer whose run's only
    // dispatch record is its EXIT, or a gap before run_start): start the loop
    // without publishing or dispatching anything, then finish.
    loop.run_until(end);
  }
  loop.finish();
  return report;
}

}  // namespace talos::event
