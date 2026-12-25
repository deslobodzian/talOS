#pragma once

// What the launcher's process tests share: the framework-owned fixture
// config, describing stub nodes, topic endpoint shapes, and manifest.json
// read as JSON rather than scraped as text. Files go in a test's own
// talos::testing::ScopedTempDir, so no path is derived from the process id.

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "nlohmann/json.hpp"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/process/test_support.h"

namespace talos::launcher::testing {

// A framework-owned fixture: the launcher's discovery logic is robot-agnostic,
// so its tests must not read any particular robot's configuration. Two
// critical members on two periods, each owning one motor, and no simulation
// gateway (a test that wants one passes its sim_gateway key).
inline constexpr std::string_view kFixtureToml = R"([robot]
name = "launcher_fixture"
period_us = 5000

[subsystems.alpha]
node = "//example/alpha:node"
period_us = 5000

[subsystems.alpha.motors.m1]
type = "TalonFX"
bus = "can_s2"
can_id = 1

[subsystems.beta]
node = "//example/beta:node"
period_us = 10000

[subsystems.beta.motors.m2]
type = "TalonFX"
bus = "can_s2"
can_id = 2
)";

// Writes kFixtureToml to `dir`/robot.toml, with `robot_keys` (whole TOML
// lines) first in its [robot] table, and returns that path.
std::string WriteFixtureToml(const talos::testing::ScopedTempDir& dir,
                             std::string_view robot_keys = {});

// What stub `node` describes itself as: target //example/<node>:node, or the
// hardware bridge's target for "hardware_node", as the fixture config names.
introspect::Description StubDescription(
    std::string_view node,
    std::vector<introspect::naming::SourceShape> sources = {});

// A /bin/sh script that answers --describe with `description`, written by
// the real writer (hand-typed JSON would pass the day describe.h changed
// shape), and otherwise runs `body`.
std::string DescribingScript(const introspect::Description& description,
                             std::string_view body);

// Writes `script` to `dir`/`name` as an executable whose first exec is
// already paid (testdata/first_exec.h) and returns its path.
std::string WriteStub(const talos::testing::ScopedTempDir& dir,
                      std::string_view name, std::string_view script);

// WriteStub of DescribingScript(StubDescription(node), body).
std::string WriteDescribingStub(const talos::testing::ScopedTempDir& dir,
                                std::string_view name, std::string_view node,
                                std::string_view body);

// The message size Sender and Watcher describe unless told otherwise.
inline constexpr std::uint32_t kEndpointBytes = 48;

// A topic endpoint as a node describes it. The schema follows the size, so
// two endpoints of one size agree on the topic and of two sizes do not.
introspect::naming::SourceShape Endpoint(event::SourceKind kind,
                                         std::string topic,
                                         std::uint32_t bytes);
introspect::naming::SourceShape Sender(std::string topic,
                                       std::uint32_t bytes = kEndpointBytes);
introspect::naming::SourceShape Watcher(std::string topic,
                                        std::uint32_t bytes = kEndpointBytes);

// `session_dir`/manifest.json, parsed. Throws when it is missing or is not
// JSON (the launcher replaces it by rename, so a reader never sees half).
nlohmann::json LoadManifestJson(const std::filesystem::path& session_dir);

// The `nodes` entry named `name`, or nullptr when the manifest has none.
const nlohmann::json* ManifestNode(const nlohmann::json& manifest,
                                   std::string_view name);

// The `runs` of the node named `name`, first first; an empty array when the
// manifest has no such node or the node lists no runs.
nlohmann::json ManifestRuns(const nlohmann::json& manifest,
                            std::string_view name);

// The integer `key` of a manifest object (a node, a run, or the document);
// nullopt when absent, not an integer, or past int64's range.
std::optional<std::int64_t> EntryInteger(const nlohmann::json& entry,
                                         std::string_view key);

}  // namespace talos::launcher::testing
