#include "talOS/launcher/launcher_test_support.h"

#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "talOS/events/session_manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/process/test_support.h"

namespace talos::launcher::testing {
namespace {

constexpr std::string_view kRobotTable = "[robot]\n";
constexpr std::string_view kHardwareNode = "hardware_node";
constexpr std::string_view kHardwareNodeTarget = "//talOS/bridge:hardware_node";

// Endpoint's synthetic schema: a name and hash per message size, so equal
// sizes agree and unequal sizes disagree, with a ring shape any size fits.
constexpr std::string_view kEndpointSchemaPrefix = "launcher_test.Message";
constexpr std::uint64_t kEndpointSchemaHashBase = 0x1000;
constexpr std::uint32_t kEndpointAlignmentBytes = 8;
constexpr std::uint32_t kEndpointSlots = 1024;

}  // namespace

std::string WriteFixtureToml(const talos::testing::ScopedTempDir& dir,
                             std::string_view robot_keys) {
  std::string toml{kFixtureToml};
  toml.insert(toml.find(kRobotTable) + kRobotTable.size(), robot_keys);
  return dir.write("robot.toml", toml).string();
}

introspect::Description StubDescription(
    std::string_view node,
    std::vector<introspect::naming::SourceShape> sources) {
  introspect::Description description;
  description.name = std::string{node};
  description.target = node == kHardwareNode
                           ? std::string{kHardwareNodeTarget}
                           : "//example/" + std::string{node} + ":node";
  description.sources = std::move(sources);
  return description;
}

std::string DescribingScript(const introspect::Description& description,
                             std::string_view body) {
  return "#!/bin/sh\n"
         "for arg in \"$@\"; do\n"
         "  if [ \"$arg\" = \"--describe\" ]; then\n"
         "    cat <<'TALOS_DESCRIBE'\n" +
         introspect::DescribeToJson(description) +
         "TALOS_DESCRIBE\n"
         "    exit 0\n"
         "  fi\n"
         "done\n" +
         std::string{body};
}

std::string WriteStub(const talos::testing::ScopedTempDir& dir,
                      std::string_view name, std::string_view script) {
  return WriteWarmStub(dir.file(name).string(), script);
}

std::string WriteDescribingStub(const talos::testing::ScopedTempDir& dir,
                                std::string_view name, std::string_view node,
                                std::string_view body) {
  return WriteStub(dir, name, DescribingScript(StubDescription(node), body));
}

introspect::naming::SourceShape Endpoint(event::SourceKind kind,
                                         std::string topic,
                                         std::uint32_t bytes) {
  introspect::naming::SourceShape shape;
  shape.kind = kind;
  shape.name = std::move(topic);
  shape.message_bytes = bytes;
  shape.schema = std::string{kEndpointSchemaPrefix} + std::to_string(bytes);
  shape.schema_hash = kEndpointSchemaHashBase + bytes;
  shape.alignment = kEndpointAlignmentBytes;
  shape.slots = kEndpointSlots;
  return shape;
}

introspect::naming::SourceShape Sender(std::string topic, std::uint32_t bytes) {
  return Endpoint(event::SourceKind::SENDER, std::move(topic), bytes);
}

introspect::naming::SourceShape Watcher(std::string topic,
                                        std::uint32_t bytes) {
  return Endpoint(event::SourceKind::WATCHER, std::move(topic), bytes);
}

nlohmann::json LoadManifestJson(const std::filesystem::path& session_dir) {
  const std::filesystem::path path =
      session_dir / event::session_manifest::kFileName;
  const std::string text = talos::testing::ReadTextFile(path);
  nlohmann::json manifest =
      nlohmann::json::parse(text, /*cb=*/nullptr, /*allow_exceptions=*/false);
  if (manifest.is_discarded() || !manifest.is_object()) {
    throw std::runtime_error(path.string() + " is not a JSON object:\n" + text);
  }
  return manifest;
}

const nlohmann::json* ManifestNode(const nlohmann::json& manifest,
                                   std::string_view name) {
  const auto nodes = manifest.find(event::session_manifest::kNodes);
  if (nodes == manifest.end() || !nodes->is_array()) return nullptr;
  for (const nlohmann::json& node : *nodes) {
    const auto node_name = node.find("name");
    if (node_name != node.end() && node_name->is_string() &&
        node_name->get_ref<const std::string&>() == name) {
      return &node;
    }
  }
  return nullptr;
}

nlohmann::json ManifestRuns(const nlohmann::json& manifest,
                            std::string_view name) {
  const nlohmann::json* node = ManifestNode(manifest, name);
  if (node == nullptr) return nlohmann::json::array();
  const auto runs = node->find("runs");
  if (runs == node->end() || !runs->is_array()) {
    return nlohmann::json::array();
  }
  return *runs;
}

std::optional<std::int64_t> EntryInteger(const nlohmann::json& entry,
                                         std::string_view key) {
  if (!entry.is_object()) return std::nullopt;
  const auto value = entry.find(key);
  if (value == entry.end() || !value->is_number_integer()) return std::nullopt;
  // A uint64 member (session_id) past int64's range does not wrap negative.
  if (value->is_number_unsigned() &&
      value->get<std::uint64_t>() >
          static_cast<std::uint64_t>(
              std::numeric_limits<std::int64_t>::max())) {
    return std::nullopt;
  }
  return value->get<std::int64_t>();
}

}  // namespace talos::launcher::testing
