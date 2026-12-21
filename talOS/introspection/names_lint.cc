#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/introspection/names.h"
#include "talOS/introspection/names_internal.h"
#include "talOS/schema/identity.h"

namespace talos::introspect::naming {

namespace {

// A finding names a node by the roster's name for it (its `[subsystems.<name>]`
// key), and, when its binary describes itself otherwise, by that name too:
// the user finds the first in the config, and the check judged the second.
const std::string& RosterName(const NodeShape& node) {
  return node.roster_name.empty() ? node.name : node.roster_name;
}

// Empty, or ` (its binary describes itself as '<name>')`.
std::string DescribedAs(const NodeShape& node) {
  if (node.roster_name.empty() || node.roster_name == node.name) return {};
  return " (its binary describes itself as '" + node.name + "')";
}

// `alpha`, or `alpha (its binary describes itself as 'beta')`.
std::string ShownName(const NodeShape& node) {
  return RosterName(node) + DescribedAs(node);
}

// `'alpha'`, or `'alpha' (its binary describes itself as 'beta')`.
std::string QuotedName(const NodeShape& node) {
  return "'" + RosterName(node) + "'" + DescribedAs(node);
}

std::string JoinNames(const std::vector<std::string>& names) {
  std::string joined;
  for (const auto& name : names) {
    joined += (joined.empty() ? "" : ", ") + name;
  }
  return joined;
}

void AddDiagnostic(std::vector<Diagnostic>& out, Severity severity,
                   std::string subject, std::string message) {
  out.push_back({severity, std::move(subject), std::move(message)});
}

// Why `node` may not write `source`, a topic of the `hw` namespace, or nullopt
// (REQ-SAFE-27).
std::optional<std::string> HardwareWriterProblem(const NodeShape& node,
                                                 const SourceShape& source) {
  const std::string writer = "is written by " + QuotedName(node);
  if (!IsHardwareRequest(source.name)) {
    if (node.hardware_bridge) return std::nullopt;
    return writer + "; the hw namespace is written only by the hardware " +
           "bridge (the roster's '" + std::string{kHardwareBridgeNode} +
           "'), except each node's own " + HardwareRequestTopic("<node>");
  }
  if (source.name != HardwareRequestTopic(node.name)) {
    return writer + ", but the only hardware request a node writes is its " +
           "own, " + HardwareRequestTopic(node.name);
  }
  if ((source.flags & kSourceFlagHardwareRequest) == 0) {
    return writer + " outside its devices layer; a hardware request " +
           "leaves only through the devices-layer flush after update(), " +
           "which gates it on robot_enabled and applies the motor limits " +
           "(command the node's devices instead of publishing a request), " +
           "or the binary predates the hardware_request attribute; rebuild " +
           "it";
  }
  return std::nullopt;
}

bool IsOwnTargetLane(const NodeShape& node, const SourceShape& source) {
  return IsTargetLane(source.name) &&
         detail::Segments(source.name)[0] == node.name;
}

bool IsTargetLaneRead(const NodeShape& node, const SourceShape& source) {
  return IsReader(source.kind) && !source.observer() &&
         (IsOwnTargetLane(node, source) ||
          !schema::EnvelopeInner(source.schema).empty());
}

struct TargetPolicyView {
  const TargetSources& target_sources;
  const TargetModeSources& target_mode_sources;
  const TargetLanes& target_lanes;

  // A subsystem's policy sources in any mode.
  std::vector<std::string> PolicySources(std::string_view subsystem) const {
    std::vector<std::string> all;
    const auto add_source = [&all](const std::string& source) {
      if (std::find(all.begin(), all.end(), source) == all.end()) {
        all.push_back(source);
      }
    };
    if (const auto it = target_sources.find(subsystem);
        it != target_sources.end()) {
      for (const auto& source : it->second) add_source(source);
    }
    if (const auto it = target_mode_sources.find(subsystem);
        it != target_mode_sources.end()) {
      for (const auto& [mode, sources] : it->second) {
        for (const auto& source : sources) add_source(source);
      }
    }
    return all;
  }

  // Where `subsystem`'s Target reads `source` (TargetLanes).
  std::string EffectiveLane(std::string_view subsystem,
                            std::string_view source) const {
    if (const auto sub = target_lanes.find(subsystem);
        sub != target_lanes.end()) {
      if (const auto lane = sub->second.find(source);
          lane != sub->second.end()) {
        return lane->second;
      }
    }
    return detail::JoinTargetLane(subsystem, source);
  }

  // Whether `source`'s effective lane is its own alone: its policy name, or a
  // name a remap gave it under `/<subsystem>/target/` that no other source of
  // the subsystem reads or is named by.
  bool LaneIsSources(std::string_view subsystem,
                     std::string_view source) const {
    const std::string lane = EffectiveLane(subsystem, source);
    if (lane == detail::JoinTargetLane(subsystem, source)) return true;
    if (!IsTargetLane(lane) || detail::Segments(lane)[0] != subsystem) {
      return false;
    }
    for (const auto& other : PolicySources(subsystem)) {
      if (other == source) continue;
      if (lane == detail::JoinTargetLane(subsystem, other) ||
          lane == EffectiveLane(subsystem, other)) {
        return false;
      }
    }
    return true;
  }

  // Whether a remap gave `lane`, a lane of `subsystem`, to one of its policy
  // sources as that source's own.
  bool IsRemappedLane(std::string_view subsystem, std::string_view lane) const {
    const auto all = PolicySources(subsystem);
    return std::any_of(all.begin(), all.end(), [&](const std::string& source) {
      return EffectiveLane(subsystem, source) == lane &&
             LaneIsSources(subsystem, source);
    });
  }

  // A configured subsystem's teleop-policy lane by name or remap (REQ-SAFE-14).
  bool IsTeleopTargetLane(std::string_view topic) const {
    const bool lane_shaped = IsTargetLane(topic);
    const auto segments =
        lane_shaped ? detail::Segments(topic) : std::vector<std::string_view>{};
    for (const auto& [subsystem, policy] : target_mode_sources) {
      const auto teleop = policy.find("teleop");
      if (teleop == policy.end()) continue;
      for (const auto& source : teleop->second) {
        if ((lane_shaped && subsystem == segments[0] &&
             source == segments[2]) ||
            EffectiveLane(subsystem, source) == topic) {
          return true;
        }
      }
    }
    return false;
  }
};

struct TopicFacts {
  std::string name;
  std::vector<std::string> writers;
  std::vector<std::string> readers;
  // Regular readers and observers, in declaration order.
  std::vector<std::string> all_readers;
  // Readers whose end is neither optional nor external: `optional` is one
  // reader's tolerance of a missing writer, so it exempts only that reader.
  std::vector<std::string> required_readers;
  std::size_t reader_count{0};  // Observers also consume transport slots.
  bool exempt{false};           // Any end declared external or optional.
  bool external{false};         // Any end declared external.
  std::uint32_t message_bytes{0};
  std::string first_size_from;
  std::string schema;  // the first end's that declared one
  std::uint64_t schema_hash{0};
  std::string first_schema_from;
  std::uint32_t alignment{0};
  std::uint32_t slots{0};
  std::string first_layout_from;
};

TopicFacts& FindOrAddTopic(std::vector<TopicFacts>& topics,
                           const std::string& name) {
  for (auto& topic : topics) {
    if (topic.name == name) return topic;
  }
  return topics.emplace_back(TopicFacts{.name = name});
}

void CheckWriterAlertFields(const NodeShape& node, const SourceShape& source,
                            const std::string& role,
                            std::vector<Diagnostic>& out) {
  if (source.bfbs.empty()) return;
  const auto alerts = detail::AlertPrefixedFields(source.bfbs, source.schema);
  if (!alerts.error.empty()) {
    AddDiagnostic(out, Severity::ERROR, source.name,
                  alerts.error + " (written by " + ShownName(node) + ")");
    return;
  }
  for (const auto& field : alerts.fields) {
    const auto alert = ParseAlertField(field.name);
    if (!alert) {
      AddDiagnostic(out, Severity::ERROR, source.name,
                    "field '" + field.path + "' (written by " +
                        ShownName(node) +
                        ") starts with 'alert_' but is not "
                        "alert_<error|warning|info>_<name>");
    } else if (!field.is_bool) {
      AddDiagnostic(out, Severity::ERROR, source.name,
                    "alert field '" + field.path + "' (written by " +
                        ShownName(node) +
                        ") is not a bool; an alert is active while true");
    } else if (role != "status") {
      AddDiagnostic(out, Severity::ERROR, source.name,
                    "alert field '" + field.path + "' (written by " +
                        ShownName(node) + ") is in a '" + role +
                        "' topic; an alert belongs to its node's 'status' "
                        "topic, the health it reports");
    }
  }
}

void CheckSourceShapeConsistency(const NodeShape& node,
                                 const SourceShape& source, TopicFacts& topic,
                                 std::vector<Diagnostic>& out) {
  // Two types on one topic: named by schema identity, which also catches two
  // same-size types a size check cannot tell apart. A shape without a schema
  // (a registry snapshot) falls back to its size alone.
  bool schema_conflict = false;
  if (!source.schema.empty()) {
    if (topic.schema.empty()) {
      topic.schema = source.schema;
      topic.schema_hash = source.schema_hash;
      topic.first_schema_from = ShownName(node);
    } else if (topic.schema != source.schema ||
               topic.schema_hash != source.schema_hash) {
      schema_conflict = true;
      AddDiagnostic(out, Severity::ERROR, source.name,
                    "used with two schemas: " +
                        schema::Describe(topic.schema, topic.schema_hash) +
                        " by " + topic.first_schema_from + ", " +
                        schema::Describe(source.schema, source.schema_hash) +
                        " by " + ShownName(node));
    }
  }
  if (source.message_bytes != 0) {
    if (topic.message_bytes == 0) {
      topic.message_bytes = source.message_bytes;
      topic.first_size_from = ShownName(node);
    } else if (topic.message_bytes != source.message_bytes &&
               !schema_conflict) {
      AddDiagnostic(out, Severity::ERROR, source.name,
                    "used with two message sizes: " +
                        std::to_string(topic.message_bytes) + " bytes by " +
                        topic.first_size_from + ", " +
                        std::to_string(source.message_bytes) + " bytes by " +
                        ShownName(node));
    }
  }
  // Every end opens the segment the launcher creates with the first end's ring
  // layout, so another layout could not attach to it.
  if (source.slots != 0 && !schema_conflict) {
    if (topic.slots == 0) {
      topic.alignment = source.alignment;
      topic.slots = source.slots;
      topic.first_layout_from = ShownName(node);
    } else if (topic.slots != source.slots ||
               topic.alignment != source.alignment) {
      AddDiagnostic(
          out, Severity::ERROR, source.name,
          "used with two ring layouts: " + std::to_string(topic.slots) +
              " slots aligned to " + std::to_string(topic.alignment) + " by " +
              topic.first_layout_from + ", " + std::to_string(source.slots) +
              " slots aligned to " + std::to_string(source.alignment) + " by " +
              ShownName(node));
    }
  }
}

void CollectNodesAndTopics(const std::vector<NodeShape>& nodes,
                           const TargetPolicyView& policy,
                           std::vector<std::string>& seen_names,
                           std::vector<TopicFacts>& topics,
                           std::vector<Diagnostic>& out) {
  for (const auto& node : nodes) {
    const std::string& subject = RosterName(node);
    if (auto problem = CheckNodeName(node.name)) {
      AddDiagnostic(out, Severity::ERROR,
                    subject.empty() ? "<unnamed node>" : subject,
                    *problem + DescribedAs(node));
    }
    if (!node.target.empty()) {
      if (auto problem = CheckNodeTarget(node.name, node.target)) {
        AddDiagnostic(out, Severity::ERROR, subject,
                      *problem + DescribedAs(node));
      }
    }
    if (std::find(seen_names.begin(), seen_names.end(), node.name) !=
        seen_names.end()) {
      AddDiagnostic(
          out, Severity::ERROR, subject,
          "two nodes are registered under this name; a name identifies one "
          "process" +
              DescribedAs(node));
    }
    seen_names.push_back(node.name);

    for (const auto& source : node.sources) {
      if (!IsSender(source.kind) && !IsReader(source.kind)) continue;

      if (auto problem = CheckTopicName(source.name)) {
        AddDiagnostic(out, Severity::ERROR,
                      source.name.empty() ? "<unnamed topic>" : source.name,
                      *problem + " (declared by " + ShownName(node) + ")");
        continue;
      }

      auto& topic = FindOrAddTopic(topics, source.name);
      topic.exempt = topic.exempt || source.external() || source.optional();
      topic.external = topic.external || source.external();
      if (IsSender(source.kind)) {
        topic.writers.push_back(ShownName(node));
        // Only the writing end makes a claim about the subject.
        const auto segments = detail::Segments(source.name);
        const std::string owner{segments[0]};
        const std::string role{segments[1]};
        if (owner == "hw") {
          if (auto problem = HardwareWriterProblem(node, source)) {
            AddDiagnostic(out, Severity::ERROR, source.name, *problem);
          }
        }
        CheckWriterAlertFields(node, source, role, out);
        if (source.relay() && IsTargetLane(source.name)) {
          AddDiagnostic(out, Severity::ERROR, source.name,
                        "is a target lane and cannot be published by relay " +
                            QuotedName(node));
        }
        if (!detail::OneOf(kReservedOwners, owner)) {
          if (detail::OneOf(kOwnerPublishedRoles, role) && owner != node.name &&
              !source.relay()) {
            AddDiagnostic(out, Severity::ERROR, source.name,
                          "carries the state of '" + owner +
                              "' but is published by " + QuotedName(node) +
                              "; a '" + role +
                              "' topic is published by its own subject");
          }
          if (detail::OneOf(kOwnerConsumedRoles, role) && owner == node.name) {
            AddDiagnostic(
                out, Severity::ERROR, source.name,
                "is published by " + QuotedName(node) +
                    ", which is also its subject; a '" + role +
                    "' topic is written by whoever is asking, not by the "
                    "subsystem being asked");
          }
          if (IsTargetLane(source.name) && owner != node.name) {
            const std::string lane_source{segments[2]};
            const auto owner_policy = policy.target_sources.find(owner);
            if (owner_policy != policy.target_sources.end() &&
                std::find(owner_policy->second.begin(),
                          owner_policy->second.end(),
                          lane_source) == owner_policy->second.end() &&
                !policy.IsRemappedLane(owner, source.name)) {
              AddDiagnostic(out, Severity::ERROR, source.name,
                            "is written by " + QuotedName(node) + ", but '" +
                                lane_source + "' is in no mode of " + owner +
                                "'s target policy, so " + owner +
                                " never reads it; list it in [robot.targets] "
                                "or " +
                                owner + "'s [targets]");
            }
          }
        }
      } else if (!source.observer()) {
        topic.readers.push_back(ShownName(node));
        if (!source.optional() && !source.external()) {
          topic.required_readers.push_back(ShownName(node));
        }
      }
      if (IsReader(source.kind)) {
        topic.all_readers.push_back(ShownName(node));
        ++topic.reader_count;
      }

      CheckSourceShapeConsistency(node, source, topic, out);
    }
  }
}

void CheckTopicGraph(const std::vector<NodeShape>& nodes,
                     const std::vector<std::string>& seen_names,
                     const std::vector<TopicFacts>& topics,
                     std::vector<Diagnostic>& out) {
  for (const auto& topic : topics) {
    const std::string owner{detail::Segments(topic.name)[0]};
    if (!detail::OneOf(kReservedOwners, owner) &&
        std::find(seen_names.begin(), seen_names.end(), owner) ==
            seen_names.end()) {
      const auto keyed = std::find_if(nodes.begin(), nodes.end(),
                                      [&owner](const NodeShape& node) {
                                        return RosterName(node) == owner;
                                      });
      AddDiagnostic(
          out, Severity::WARNING, topic.name,
          keyed != nodes.end()
              ? "the owner segment names '" + owner +
                    "', a subsystem whose binary describes itself as '" +
                    keyed->name + "' and runs under that name, so no " +
                    "node in this session owns '/" + owner + "/...' topics"
              : "the owner segment names '" + owner +
                    "', which is not a node in this session and not a "
                    "reserved namespace");
    }
    if (owner == "test") {
      AddDiagnostic(
          out, Severity::ERROR, topic.name,
          "the 'test' namespace is for tests; a node in a session must not "
          "use it");
    }

    if (topic.reader_count > kMaxTopicReaders) {
      AddDiagnostic(out, Severity::ERROR, topic.name,
                    "has " + std::to_string(topic.reader_count) +
                        " readers; RTMS reader limit is " +
                        std::to_string(kMaxTopicReaders) +
                        " (including observers)");
    }
    if (topic.writers.size() > 1) {
      AddDiagnostic(out, Severity::ERROR, topic.name,
                    "has " + std::to_string(topic.writers.size()) +
                        " writers (" + JoinNames(topic.writers) +
                        "); one writer per topic is what keeps the dispatch "
                        "log replayable");
    } else if (topic.writers.empty() && !topic.external &&
               (!topic.exempt || !topic.required_readers.empty())) {
      AddDiagnostic(
          out, Severity::ERROR, topic.name,
          "is read by " +
              JoinNames(topic.exempt ? topic.required_readers
                                     : topic.all_readers) +
              " but nothing publishes it; either the writer is missing or the "
              "two ends are spelled differently");
    } else if (topic.writers.empty() && !topic.readers.empty() &&
               IsTargetLane(topic.name)) {
      AddDiagnostic(out, Severity::WARNING, topic.name,
                    "is read as a target lane by " + JoinNames(topic.readers) +
                        " but nothing writes it yet");
    } else if (topic.writers.empty() && !topic.readers.empty() &&
               !topic.external &&
               detail::OneOf(kOwnerPublishedRoles,
                             detail::Segments(topic.name)[1]) &&
               std::find(seen_names.begin(), seen_names.end(), owner) !=
                   seen_names.end()) {
      AddDiagnostic(out, Severity::WARNING, topic.name,
                    "is read by " + JoinNames(topic.readers) +
                        ", each declaring it optional, but '" + owner +
                        "' publishes no such topic; the reader misspelled it "
                        "or '" +
                        owner + "' does not publish it in this configuration");
    }
    // reader_count counts observers too (kSourceFlagObserver); readers does
    // not. An observer reads an owner's feed by design, but no instruction is
    // acted on by an observer alone.
    const std::string role{detail::Segments(topic.name)[1]};
    if (!topic.exempt && topic.reader_count == 0) {
      AddDiagnostic(out, Severity::WARNING, topic.name,
                    "is published but nothing subscribes to it");
    } else if (!topic.exempt && topic.readers.empty() &&
               !ObserverReads(topic.name)) {
      AddDiagnostic(
          out, Severity::WARNING, topic.name,
          "is read only by observers (telemetry); nothing acts on a '" + role +
              "' topic, so its reader is missing or subscribes to a "
              "differently spelled topic");
    }
  }
}

void CheckTargetLaneRemaps(const std::vector<NodeShape>& nodes,
                           const TargetPolicyView& policy,
                           bool require_target_coverage,
                           std::vector<Diagnostic>& out) {
  const auto untied = [&](const NodeShape& node, std::string message) {
    message +=
        " in [subsystems." + RosterName(node) + ".remap]" + DescribedAs(node);
    if (require_target_coverage) {
      message +=
          "; [robot] require_target_coverage (which commissioned = true "
          "sets) refuses it";
    }
    AddDiagnostic(out,
                  require_target_coverage ? Severity::ERROR : Severity::WARNING,
                  RosterName(node), std::move(message));
  };

  for (const auto& node : nodes) {
    bool consumes_targets = false;
    for (const auto& source : node.sources) {
      if (!IsTargetLaneRead(node, source)) continue;
      consumes_targets = true;
      if (IsOwnTargetLane(node, source)) continue;
      untied(node, "reads a target envelope at " + source.name +
                       ", which is not a lane of its own (/" + node.name +
                       "/target/<name>): a remap moved a talos::Target's "
                       "lane off its subsystem, so its target policy, its "
                       "writer and target coverage cannot judge it; move it "
                       "under /" +
                       node.name + "/target/ or remove the entry");
    }
    if (!consumes_targets) continue;
    const auto all = policy.PolicySources(node.name);
    for (const auto& source : all) {
      const std::string lane = policy.EffectiveLane(node.name, source);
      if (policy.LaneIsSources(node.name, source) || !IsTargetLane(lane) ||
          detail::Segments(lane)[0] != node.name) {
        continue;
      }
      const bool read = std::any_of(
          node.sources.begin(), node.sources.end(), [&](const SourceShape& s) {
            return IsTargetLaneRead(node, s) && s.name == lane;
          });
      if (!read) continue;
      std::vector<std::string> others;
      for (const auto& other : all) {
        if (other != source &&
            (lane == detail::JoinTargetLane(node.name, other) ||
             lane == policy.EffectiveLane(node.name, other))) {
          others.push_back(other);
        }
      }
      untied(node, "reads its '" + source + "' target lane at " + lane +
                       ", a name a remap gave it that its '" +
                       JoinNames(others) +
                       "' lane also uses, so that lane cannot be tied to one "
                       "policy source and target coverage does not count it; "
                       "give each source a name of its own");
    }
  }
}

void CheckHardwareRequestTargets(const std::vector<NodeShape>& nodes,
                                 bool require_target_coverage,
                                 std::vector<Diagnostic>& out) {
  // The devices flush drives a node's outputs only in a tick in which one of
  // its talos::Targets returned a target (REQ-SAFE-41), unless its constructor
  // lifted that gate (REQ-SAFE-42).
  for (const auto& node : nodes) {
    const auto request = std::find_if(
        node.sources.begin(), node.sources.end(), [](const SourceShape& s) {
          return IsSender(s.kind) &&
                 (s.flags & kSourceFlagHardwareRequest) != 0;
        });
    if (request == node.sources.end()) continue;
    if ((request->flags & kSourceFlagUntargetedOutputs) != 0) {
      std::string message =
          "drives its outputs without a live target: its constructor called "
          "AllowUntargetedOutputs, so the devices flush gates them on "
          "robot_enabled alone, and no Driver Station mode, mode generation "
          "or operator arming reaches them (REQ-SAFE-42); for a test or bench "
          "fixture only" +
          DescribedAs(node);
      if (require_target_coverage) {
        message +=
            "; [robot] require_target_coverage (which commissioned = true "
            "sets) refuses it: drive the node from a talos::Target";
      }
      AddDiagnostic(
          out, require_target_coverage ? Severity::ERROR : Severity::WARNING,
          RosterName(node), std::move(message));
      continue;
    }
    const bool reads_a_lane = std::any_of(
        node.sources.begin(), node.sources.end(),
        [&](const SourceShape& s) { return IsTargetLaneRead(node, s); });
    if (!reads_a_lane) {
      AddDiagnostic(
          out, Severity::WARNING, RosterName(node),
          "writes " + request->name +
              " but reads no target lane of its own and does not opt out, so "
              "the devices flush keeps every output neutral (REQ-SAFE-01); "
              "set each output from the target its talos::Target's get() "
              "returns" +
              DescribedAs(node));
    }
  }
}

void CheckTargetCoverage(const std::vector<NodeShape>& nodes,
                         const TargetPolicyView& policy,
                         const std::vector<TopicFacts>& topics,
                         std::vector<Diagnostic>& out) {
  for (const auto& node : nodes) {
    const bool consumes_targets = std::any_of(
        node.sources.begin(), node.sources.end(),
        [&](const SourceShape& s) { return IsTargetLaneRead(node, s); });
    if (!consumes_targets) continue;
    const auto node_policy = policy.target_mode_sources.find(node.name);
    if (node_policy == policy.target_mode_sources.end()) continue;
    const auto reads = [&node](const std::string& lane) {
      return std::any_of(
          node.sources.begin(), node.sources.end(), [&](const SourceShape& s) {
            return IsReader(s.kind) && !s.observer() && s.name == lane;
          });
    };
    for (const auto& [mode, sources] : node_policy->second) {
      if (sources.empty()) continue;
      bool covered = false;
      std::vector<std::string> lanes;
      std::vector<std::string> unread;
      std::vector<std::string> untied_lanes;
      for (const auto& source : sources) {
        lanes.push_back(policy.EffectiveLane(node.name, source));
        if (!reads(lanes.back())) {
          unread.push_back(lanes.back());
          continue;
        }
        if (!policy.LaneIsSources(node.name, source)) {
          untied_lanes.push_back(lanes.back());
          continue;
        }
        const auto topic = std::find_if(topics.begin(), topics.end(),
                                        [&lanes](const TopicFacts& facts) {
                                          return facts.name == lanes.back();
                                        });
        covered = covered || (topic != topics.end() && !topic->writers.empty());
      }
      if (!covered) {
        std::string message = "target coverage required for mode '" + mode +
                              "', but none of its policy lanes is both "
                              "read by it and written: " +
                              JoinNames(lanes);
        if (!unread.empty()) {
          message += " (it does not read " + JoinNames(unread) + ")";
        }
        if (!untied_lanes.empty()) {
          message += " (a remap moved " + JoinNames(untied_lanes) +
                     " where it cannot be tied to its source)";
        }
        message += DescribedAs(node);
        AddDiagnostic(out, Severity::ERROR, RosterName(node),
                      std::move(message));
      }
    }
  }
}

void CheckOperatorProducerPaths(const std::vector<NodeShape>& nodes,
                                const TargetPolicyView& policy,
                                std::vector<Diagnostic>& out) {
  // REQ-CONTRACT-09, REQ-RT-16: warn when an operator producer's shortest
  // command-flow path to an actuator owner exceeds kMaxOperatorToActuatorHops
  // node hops, and reject teleop target lanes written without OperatorArming
  // (REQ-SAFE-14).
  const std::size_t n = nodes.size();
  std::vector<bool> is_operator_producer(n, false);
  std::vector<bool> is_actuator_owner(n, false);
  const auto is_command_role = [](std::string_view role) {
    return role == "target" || role == "request" || role == "command";
  };
  struct TopicCommandEdges {
    bool is_target_lane{false};
    std::vector<std::size_t> writers;
    std::vector<std::size_t> teleop_writers;
    std::vector<std::size_t> readers;
  };
  std::map<std::string_view, TopicCommandEdges> topic_edges;

  for (std::size_t i = 0; i < n; ++i) {
    const auto& node = nodes[i];
    if (node.hardware_bridge) continue;
    bool reads_driver_station = false;
    bool writes_teleop_lane = false;
    for (const auto& source : node.sources) {
      if (IsSender(source.kind) &&
          (source.flags & kSourceFlagHardwareRequest) != 0) {
        is_actuator_owner[i] = true;
      }
      if (IsReader(source.kind) && !source.observer() &&
          source.name == kDriverStationTopic &&
          (source.flags & kSourceFlagInternalDriverStation) == 0) {
        reads_driver_station = true;
      }
      const bool teleop_lane =
          IsSender(source.kind) && policy.IsTeleopTargetLane(source.name);
      if (teleop_lane) writes_teleop_lane = true;
      if (!IsSender(source.kind) && !IsReader(source.kind)) continue;
      if (CheckTopicName(source.name)) continue;
      const auto segments = detail::Segments(source.name);
      if (segments[0] == "hw" || !is_command_role(segments[1])) continue;
      auto& entry = topic_edges[source.name];
      if (IsTargetLane(source.name)) entry.is_target_lane = true;
      if (IsSender(source.kind)) {
        entry.writers.push_back(i);
        if (teleop_lane) entry.teleop_writers.push_back(i);
      } else if (!source.observer()) {
        entry.readers.push_back(i);
      }
    }
    if (reads_driver_station && writes_teleop_lane) {
      is_operator_producer[i] = true;
      for (const auto& source : node.sources) {
        if (IsSender(source.kind) && policy.IsTeleopTargetLane(source.name) &&
            (source.flags & kSourceFlagOperatorArming) == 0) {
          AddDiagnostic(
              out, Severity::ERROR, source.name,
              "is written by operator producer " + QuotedName(node) +
                  " without OperatorArming; open it with a "
                  "talos::OperatorArming (talos.OperatorArming in Python) so "
                  "an input held through a disable, reboot, Driver Station "
                  "dropout or stall cannot drive until released once "
                  "(REQ-SAFE-14), or the binary predates the operator_arming "
                  "attribute; rebuild it");
        }
      }
    }
  }

  std::vector<std::vector<std::size_t>> adj(n);
  std::vector<std::vector<std::size_t>> producer_adj(n);
  const auto add_edge = [](std::vector<std::vector<std::size_t>>& graph,
                           std::size_t u, std::size_t v) {
    if (u == v) return;
    if (std::find(graph[u].begin(), graph[u].end(), v) == graph[u].end()) {
      graph[u].push_back(v);
    }
  };
  for (const auto& [topic, entry] : topic_edges) {
    for (const std::size_t u : entry.writers) {
      const bool allowed_from_producer =
          !entry.is_target_lane ||
          std::find(entry.teleop_writers.begin(), entry.teleop_writers.end(),
                    u) != entry.teleop_writers.end();
      for (const std::size_t v : entry.readers) {
        add_edge(adj, u, v);
        if (allowed_from_producer) add_edge(producer_adj, u, v);
      }
    }
  }
  for (auto& neighbors : adj) std::sort(neighbors.begin(), neighbors.end());
  for (auto& neighbors : producer_adj) {
    std::sort(neighbors.begin(), neighbors.end());
  }

  const std::size_t kUnvisited = n;
  for (std::size_t p = 0; p < n; ++p) {
    if (!is_operator_producer[p]) continue;
    std::vector<std::size_t> dist(n, kUnvisited);
    std::vector<std::size_t> parent(n, kUnvisited);
    std::vector<std::size_t> queue;
    queue.reserve(n);
    dist[p] = 0;
    queue.push_back(p);
    for (std::size_t head = 0; head < queue.size(); ++head) {
      const std::size_t u = queue[head];
      if (u != p && is_actuator_owner[u]) continue;
      const auto& neighbors = (u == p) ? producer_adj[u] : adj[u];
      for (const std::size_t v : neighbors) {
        if (dist[v] != kUnvisited) continue;
        dist[v] = dist[u] + 1;
        parent[v] = u;
        queue.push_back(v);
      }
    }
    for (std::size_t a = 0; a < n; ++a) {
      if (!is_actuator_owner[a] || dist[a] == kUnvisited ||
          dist[a] <= kMaxOperatorToActuatorHops) {
        continue;
      }
      std::vector<std::size_t> path;
      for (std::size_t cur = a; cur != kUnvisited; cur = parent[cur]) {
        path.push_back(cur);
      }
      std::reverse(path.begin(), path.end());
      std::string chain;
      for (std::size_t k = 0; k < path.size(); ++k) {
        if (k > 0) chain += " -> ";
        chain += RosterName(nodes[path[k]]);
      }
      AddDiagnostic(
          out, Severity::WARNING, RosterName(nodes[p]),
          "operator producer " + QuotedName(nodes[p]) +
              " reaches actuator owner " + QuotedName(nodes[a]) + " in " +
              std::to_string(dist[a]) + " node hops (limit " +
              std::to_string(kMaxOperatorToActuatorHops) + "): " + chain);
    }
  }
}

}  // namespace

std::vector<Diagnostic> LintGraph(const std::vector<NodeShape>& nodes,
                                  const TargetSources& target_sources,
                                  const TargetModeSources& target_mode_sources,
                                  bool require_target_coverage,
                                  const TargetLanes& target_lanes) {
  std::vector<Diagnostic> out;
  const TargetPolicyView policy{target_sources, target_mode_sources,
                                target_lanes};
  std::vector<std::string> seen_names;
  std::vector<TopicFacts> topics;  // Declaration order, for stable output.

  CollectNodesAndTopics(nodes, policy, seen_names, topics, out);
  CheckTopicGraph(nodes, seen_names, topics, out);
  CheckTargetLaneRemaps(nodes, policy, require_target_coverage, out);
  CheckHardwareRequestTargets(nodes, require_target_coverage, out);
  if (require_target_coverage) {
    CheckTargetCoverage(nodes, policy, topics, out);
  }
  CheckOperatorProducerPaths(nodes, policy, out);

  std::stable_partition(out.begin(), out.end(), [](const Diagnostic& d) {
    return d.severity == Severity::ERROR;
  });
  return out;
}

}  // namespace talos::introspect::naming
