#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/config.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/schema/unit_suffix.h"
#include "talOS/telemetry/config_validation.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

// One key of a parameter value as Node::param names it, and what the
// config holds there, which decides what a read under it covers.
struct ParameterKey {
  enum class Kind { kValue, kArray, kEmptyTable };
  std::string key;
  Kind kind{Kind::kValue};
};

// The keys of one parameter value: a nested table's keys dotted
// ("detector.sigma"), an array of tables' elements indexed
// ("geometry.modules[0].x_m"). An empty table is one key, so an unknown
// table is refused like an unknown key.
void ParameterKeys(const toml::node& value, const std::string& path,
                   std::vector<ParameterKey>& out) {
  if (const toml::table* table = value.as_table()) {
    if (table->empty()) {
      out.push_back({path, ParameterKey::Kind::kEmptyTable});
      return;
    }
    for (const auto& [key, child] : *table) {
      ParameterKeys(child, path + "." + std::string{key.str()}, out);
    }
    return;
  }
  if (const toml::array* array = value.as_array()) {
    if (!array->empty() && array->is_array_of_tables()) {
      for (std::size_t i = 0; i < array->size(); ++i) {
        ParameterKeys((*array)[i], path + "[" + std::to_string(i) + "]", out);
      }
      return;
    }
    out.push_back({path, ParameterKey::Kind::kArray});
    return;
  }
  out.push_back({path, ParameterKey::Kind::kValue});
}

bool IsNumericParam(const toml::node& value) {
  const auto number = [](const toml::node& node) {
    return node.is_integer() || node.is_floating_point();
  };
  if (number(value)) return true;
  const toml::array* array = value.as_array();
  return array != nullptr && !array->empty() &&
         std::all_of(array->begin(), array->end(), number);
}

void CollectUnitlessNumericParams(const toml::table& table,
                                  const std::string& prefix,
                                  std::string& unitless) {
  for (const auto& [key, value] : table) {
    if (prefix.empty() && config::IsFrameworkSubsystemKey(key.str())) {
      continue;
    }
    const std::string path = prefix.empty()
                                 ? std::string{key.str()}
                                 : prefix + "." + std::string{key.str()};
    if (const toml::table* nested = value.as_table()) {
      CollectUnitlessNumericParams(*nested, path, unitless);
      continue;
    }
    if (!IsNumericParam(value) || schema::has_unit_suffix(key.str())) continue;
    if (!unitless.empty()) unitless += ", ";
    unitless += path;
  }
}

// Levenshtein distance, for the nearest declared key a finding suggests.
std::size_t EditDistance(std::string_view a, std::string_view b) {
  std::vector<std::size_t> row(b.size() + 1);
  for (std::size_t j = 0; j <= b.size(); ++j) row[j] = j;
  for (std::size_t i = 1; i <= a.size(); ++i) {
    std::size_t diagonal = row[0];
    row[0] = i;
    for (std::size_t j = 1; j <= b.size(); ++j) {
      const std::size_t above = row[j];
      row[j] = std::min({row[j] + 1, row[j - 1] + 1,
                         diagonal + (a[i - 1] == b[j - 1] ? 0 : 1)});
      diagonal = above;
    }
  }
  return row[b.size()];
}

bool IsTelemetryNodeTarget(std::string_view target) {
  return target == "//talOS/telemetry:node" ||
         target.ends_with("//talOS/telemetry:node");
}

std::string StripTelemetryPrefix(std::string_view message) {
  constexpr std::string_view kPrefix = "telemetry: ";
  if (message.starts_with(kPrefix)) message.remove_prefix(kPrefix.size());
  return std::string{message};
}

// Builds the DeclaredGraph that a telemetry node observes (matching
// DescribeGraph Pass 2): every answered non-reader node (excluding
// `telemetry_names`) plus the static non-`telemetry`-role SENDER endpoints
// of other answered graph readers (such as teleop's `/teleop/status`).
// Sets `have_graph` to false only when no non-telemetry, non-Studio-bridge
// roster member answered while at least one such member exists (e.g. before
// binaries are built), and lists in `unanswered` every such member that did
// not answer (the graph is then incomplete).
introspect::DeclaredGraph DeclaredGraphForTelemetry(
    const std::vector<NodeDescription>& described,
    const std::vector<std::string>& telemetry_names,
    std::string_view studio_bridge_target, bool& have_graph,
    std::vector<std::string>& unanswered) {
  auto is_telemetry = [&](std::string_view name) {
    return std::ranges::find(telemetry_names, name) != telemetry_names.end();
  };
  const std::string_view bridge_suffix = studio_bridge_target.empty()
                                             ? "//studio/bridge:studio_bridge"
                                             : studio_bridge_target;
  introspect::DeclaredGraph graph;
  std::size_t answered_other = 0;
  unanswered.clear();
  for (const auto& node : described) {
    if (is_telemetry(node.roster_name)) continue;
    const bool is_studio_bridge =
        node.roster_name == kStudioBridgeName &&
        (node.target == bridge_suffix || node.target.ends_with(bridge_suffix) ||
         node.declared.target == bridge_suffix ||
         node.declared.target.ends_with(bridge_suffix));
    if (!node.answered) {
      if (!is_studio_bridge) unanswered.push_back(node.roster_name);
      continue;
    }
    if (!is_studio_bridge) ++answered_other;
    if (!node.declared.reads_graph) {
      graph.push_back(node.declared);
      continue;
    }
    introspect::Description static_pub = node.declared;
    static_pub.sources.clear();
    for (const auto& source : node.declared.sources) {
      if (source.kind == event::SourceKind::SENDER &&
          naming::Role(source.name) != "telemetry") {
        static_pub.sources.push_back(source);
      }
    }
    if (!static_pub.sources.empty()) {
      graph.push_back(std::move(static_pub));
    }
  }
  have_graph = (answered_other > 0) || unanswered.empty();
  return graph;
}

// A finding that depends on the dictionary being complete: an error when
// every node answered --describe, else a warning naming those that did not,
// since their channels are missing from the dictionary it was checked against.
naming::Diagnostic DictionaryFinding(
    std::string subject, std::string message,
    const std::vector<std::string>& unanswered) {
  if (unanswered.empty()) {
    return {naming::Severity::ERROR, std::move(subject), std::move(message)};
  }
  std::string names;
  for (const std::string& name : unanswered) {
    if (!names.empty()) names += ", ";
    names += name;
  }
  message += " (a warning, not an error: the declared graph is incomplete, " +
             names + " did not answer --describe)";
  return {naming::Severity::WARNING, std::move(subject), std::move(message)};
}

}  // namespace

naming::TargetSources TargetSourcesOf(const config::RobotConfig& robot_config) {
  naming::TargetSources sources;
  for (const auto& [subsystem, policy] : robot_config.subsystem_targets) {
    sources.emplace(subsystem, policy.Sources());
  }
  return sources;
}

naming::TargetModeSources TargetModeSourcesOf(
    const config::RobotConfig& robot_config) {
  naming::TargetModeSources sources;
  for (const auto& [subsystem, policy] : robot_config.subsystem_targets) {
    sources.emplace(subsystem, naming::TargetModeSources::mapped_type{
                                   {"teleop", policy.teleop},
                                   {"autonomous", policy.autonomous},
                                   {"test", policy.test}});
  }
  return sources;
}

naming::TargetLanes TargetLanesOf(const config::RobotConfig& robot_config) {
  naming::TargetLanes lanes;
  for (const auto& [subsystem, policy] : robot_config.subsystem_targets) {
    auto& by_source = lanes[subsystem];
    for (const auto& source : policy.Sources()) {
      // The relative `target/<source>` its Target opens, resolved as the node
      // resolves it.
      by_source.emplace(source,
                        config::ResolveNodeTopic(robot_config, subsystem,
                                                 "target/" + source));
    }
  }
  return lanes;
}

std::vector<std::string> CanBusNamesOf(
    const config::RobotConfig& robot_config) {
  const hardware::CanBusList buses = hardware::CanBuses(robot_config.hardware);
  std::vector<std::string> names;
  names.reserve(buses.count);
  for (std::size_t i = 0; i < buses.count; ++i) {
    names.emplace_back(buses.names[i]);
  }
  return names;
}

std::vector<naming::Diagnostic> LintParameterUnits(
    const config::RobotConfig& robot_config) {
  std::vector<naming::Diagnostic> findings;
  const toml::table* subsystems =
      talos::config::TomlData(robot_config)["subsystems"].as_table();
  if (subsystems == nullptr) return findings;
  for (const auto& [subsystem, table] : *subsystems) {
    const toml::table* params = table.as_table();
    if (params == nullptr) continue;
    std::string unitless;
    CollectUnitlessNumericParams(*params, "", unitless);
    if (unitless.empty()) continue;
    findings.push_back(
        {naming::Severity::WARNING, std::string{subsystem.str()},
         "numeric parameters without a unit suffix (talOS/schema/unit_suffix.h"
         "): " +
             unitless});
  }
  return findings;
}

std::vector<naming::Diagnostic> LintParameterKeys(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described,
    const std::string& config_path) {
  std::vector<naming::Diagnostic> findings;
  const toml::table* subsystems =
      talos::config::TomlData(robot_config)["subsystems"].as_table();
  if (subsystems == nullptr) return findings;

  std::map<std::string, std::vector<std::string>, std::less<>> reads;
  std::vector<std::string> unchecked;  // Subsystems whose node's reads are
                                       // unknown.
  std::string failed;                  // Did not answer --describe.
  std::string silent;                  // Answered, without params.
  const auto append = [](std::string& list, const std::string& name) {
    list += (list.empty() ? "" : ", ") + name;
  };
  for (const auto& node : described) {
    // The hardware bridge is always the launcher's own member, never a
    // subsystem's node (Launcher::Run refuses a subsystem of its name), so
    // its describe without params says nothing about any subsystem's keys.
    if (!subsystems->contains(node.roster_name) ||
        node.roster_name == kHardwareNodeName) {
      continue;
    }
    if (!node.answered || !node.declared.params) {
      unchecked.push_back(node.roster_name);
      append(node.answered ? silent : failed, node.roster_name);
      if (node.answered) {
        findings.push_back(
            {naming::Severity::WARNING, node.roster_name,
             "its --describe reports no parameters (a binary built before "
             "they were reported?), so its subsystem keys are not checked"});
      }
      continue;
    }
    for (const auto& read : *node.declared.params) {
      reads[read.subsystem].push_back(read.key);
    }
  }

  static const std::vector<std::string> kNone;
  constexpr std::size_t kSuggestionDivisor = 3;
  for (const auto& [name_key, value] : *subsystems) {
    const std::string name{name_key.str()};
    const toml::table* table = value.as_table();
    if (table == nullptr ||
        std::ranges::find(unchecked, name) != unchecked.end()) {
      continue;
    }
    const auto found = reads.find(name);
    const std::vector<std::string>& read =
        found == reads.end() ? kNone : found->second;
    const auto covered = [&read](const ParameterKey& set) {
      const std::string& key = set.key;
      const char under = set.kind == ParameterKey::Kind::kArray        ? '['
                         : set.kind == ParameterKey::Kind::kEmptyTable ? '.'
                                                                       : '\0';
      return std::ranges::any_of(read, [&key, under](const std::string& r) {
        return r == key || (under != '\0' && r.size() > key.size() &&
                            r.starts_with(key) && r[key.size()] == under);
      });
    };
    std::vector<ParameterKey> keys;
    for (const auto& [key, child] : *table) {
      if (config::IsFrameworkSubsystemKey(key.str())) continue;
      ParameterKeys(child, std::string{key.str()}, keys);
    }
    for (const auto& set : keys) {
      if (covered(set)) continue;
      const std::string& key = set.key;
      std::string message = "parameter '" + key + "'";
      if (!config_path.empty()) {
        const auto files = config::SubsystemKeyFiles(config_path, name, key);
        for (std::size_t i = 0; i < files.size(); ++i) {
          message += (i == 0 ? " (" : ", ") + files[i];
        }
        if (!files.empty()) message += ")";
      }
      message +=
          " is read by no node's constructor; delete it from the config, or "
          "read it in the node's constructor with Node::param (node.param in "
          "Python)";
      const std::string* nearest = nullptr;
      std::size_t distance =
          std::max<std::size_t>(2, key.size() / kSuggestionDivisor) + 1;
      for (const auto& candidate : read) {
        const std::size_t d = EditDistance(key, candidate);
        if (d < distance) {
          distance = d;
          nearest = &candidate;
        }
      }
      if (nearest != nullptr) message += "; did you mean '" + *nearest + "'?";
      if (!failed.empty()) {
        message += " (" + failed +
                   " did not answer --describe; if it reads this key with "
                   "param_of, fix its probe)";
      }
      if (!silent.empty()) {
        message += " (" + silent +
                   " reports no parameters; if it reads this key with "
                   "param_of, rebuild it so its --describe reports them)";
      }
      findings.push_back({naming::Severity::ERROR, name, std::move(message)});
    }
  }
  return findings;
}

std::vector<naming::Diagnostic> LintRemapEntries(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  for (const auto& node : described) {
    if (!node.answered || node.roster_name == kHardwareNodeName) continue;
    const toml::table* remap = talos::config::GetSubsystemTable(
        robot_config, node.roster_name, "remap");
    if (remap == nullptr) continue;
    for (const auto& [key, value] : *remap) {
      const auto* to = value.as_string();
      if (to == nullptr) continue;
      const std::string topic =
          config::ResolveNodeTopic(robot_config, node.roster_name, key.str());
      const bool used = std::ranges::any_of(
          node.declared.sources, [&topic](const naming::SourceShape& source) {
            return source.kind != event::SourceKind::TIMER &&
                   source.name == topic;
          });
      if (used) continue;
      findings.push_back(
          {naming::Severity::WARNING, node.roster_name,
           "remap entry '" + std::string{key.str()} + "' = '" + to->get() +
               "' changes no topic: the node opens nothing at " + topic +
               ", so it opens no topic named '" + std::string{key.str()} +
               "'; fix the key or delete the entry"});
    }
  }
  return findings;
}

std::vector<naming::Diagnostic> LintPythonActuatorPeriods(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  for (const auto& node : described) {
    if (!node.answered || !node.declared.abi_update) continue;
    const hardware::Devices* devices =
        robot_config.GetDevices(node.roster_name);
    if (devices == nullptr || !devices->owns_actuators()) continue;
    // As the node reads it (Node's constructor), and config load has
    // already refused a period_us that is not an integer.
    std::int64_t period_us = robot_config.hardware.period_us;
    if (const toml::table* table =
            talos::config::GetSubsystemTable(robot_config, node.roster_name)) {
      period_us = (*table)["period_us"].value_or(period_us);
    }
    if (period_us >= kMinPythonActuatorPeriodUs) continue;
    findings.push_back(
        {naming::Severity::ERROR, node.roster_name,
         "a Python node owning a motor, digital output or PWM output runs at "
         "period_us " +
             std::to_string(period_us) + ", below the minimum of " +
             std::to_string(kMinPythonActuatorPeriodUs) +
             " us for one (REQ-RT-07); set its period_us to " +
             std::to_string(kMinPythonActuatorPeriodUs) +
             " or slower, or write the node in C++"});
  }
  return findings;
}

std::vector<naming::Diagnostic> LintCriticalNodes(
    const std::vector<NodeSpec>& specs,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  const std::size_t count = std::min(specs.size(), described.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& spec = specs[i];
    const auto& node = described[i];
    const bool writes_targets =
        node.answered &&
        std::any_of(node.declared.sources.begin(), node.declared.sources.end(),
                    [](const auto& source) {
                      return source.kind == event::SourceKind::SENDER &&
                             naming::IsTargetLane(source.name);
                    });
    if (!spec.critical && (spec.owns_actuators || writes_targets)) {
      findings.push_back(
          {naming::Severity::ERROR,
           node.roster_name.empty() ? spec.name : node.roster_name,
           "critical=false is forbidden for an actuator owner or target-lane "
           "producer"});
    }
  }
  return findings;
}

std::vector<naming::Diagnostic> LintTelemetryConfig(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  std::vector<std::string> telemetry_subsystems;
  if (const toml::table* subsystems =
          talos::config::TomlData(robot_config)["subsystems"].as_table()) {
    for (const auto& [key, value] : *subsystems) {
      const auto* table = value.as_table();
      if (table == nullptr) continue;
      const std::string name{key.str()};
      const std::string target = (*table)["node"].value_or(std::string{});
      bool is_telemetry = IsTelemetryNodeTarget(target) ||
                          (name == "telemetry" && table->contains("labels"));
      if (!is_telemetry) {
        for (const auto& node : described) {
          if (node.roster_name == name &&
              (IsTelemetryNodeTarget(node.target) ||
               IsTelemetryNodeTarget(node.declared.target))) {
            is_telemetry = true;
            break;
          }
        }
      }
      if (is_telemetry) telemetry_subsystems.push_back(name);
    }
  }

  bool have_graph = false;
  std::vector<std::string> unanswered;
  const introspect::DeclaredGraph graph = DeclaredGraphForTelemetry(
      described, telemetry_subsystems, robot_config.studio.bridge, have_graph,
      unanswered);

  std::vector<std::vector<telemetry::ChannelDef>> dictionaries;
  for (const std::string& name : telemetry_subsystems) {
    std::vector<std::string> include_globs{"*"};
    std::vector<std::string> exclude_globs;
    bool globs_ok = true;
    try {
      include_globs = telemetry::ReadTelemetryGlobParam(
          robot_config, name, "include", std::vector<std::string>{"*"});
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
      globs_ok = false;
    }
    try {
      exclude_globs = telemetry::ReadTelemetryGlobParam(
          robot_config, name, "exclude", std::vector<std::string>{});
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
      globs_ok = false;
    }

    std::vector<telemetry::LabelSpec> label_specs;
    bool labels_parsed = false;
    try {
      label_specs = telemetry::ParseLabelSpecs(robot_config, name);
      labels_parsed = true;
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
    }

    if (!have_graph || !globs_ok) continue;
    try {
      std::map<std::string, std::size_t> uncounted;
      std::vector<telemetry::ChannelDef> dict =
          telemetry::BuildTelemetryDictionary(graph, include_globs,
                                              exclude_globs, &uncounted);
      if (labels_parsed) {
        try {
          telemetry::ApplyLabelSpecs(label_specs, dict);
        } catch (const std::invalid_argument& error) {
          findings.push_back(DictionaryFinding(
              name, StripTelemetryPrefix(error.what()), unanswered));
        }
      }
      telemetry::CheckDictionaryChannelCap(dict, uncounted);
      static_cast<void>(telemetry::CheckDictionaryPageBudget(dict));
      dictionaries.push_back(std::move(dict));
    } catch (const std::exception& error) {
      findings.push_back(DictionaryFinding(
          name, StripTelemetryPrefix(error.what()), unanswered));
    }
  }

  if (!robot_config.studio.dashboard.empty()) {
    try {
      const telemetry::DashboardLayout layout =
          telemetry::ParseDashboardLayout(robot_config.studio.dashboard);
      if (have_graph) {
        if (!dictionaries.empty()) {
          for (const auto& dict : dictionaries) {
            try {
              telemetry::CheckDashboardAgainstDictionary(layout, dict);
            } catch (const telemetry::DashboardLayoutError& error) {
              findings.push_back(
                  DictionaryFinding("studio", error.what(), unanswered));
            }
          }
        } else if (telemetry_subsystems.empty()) {
          try {
            const std::vector<telemetry::ChannelDef> dict =
                telemetry::BuildTelemetryDictionary(graph, {"*"}, {});
            telemetry::CheckDashboardAgainstDictionary(layout, dict);
          } catch (const std::exception& error) {
            findings.push_back(
                DictionaryFinding("studio", error.what(), unanswered));
          }
        }
      }
    } catch (const telemetry::DashboardLayoutError& error) {
      findings.push_back({naming::Severity::ERROR, "studio", error.what()});
    }
  }

  return findings;
}

}  // namespace talos::launcher
