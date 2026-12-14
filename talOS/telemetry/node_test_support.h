#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "geometry/geometry_generated.h"
#include "schema_test/shapes_generated.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/telemetry/node.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace talos::telemetry::test_support {

struct SubsystemToml {
  std::string_view name;
  std::string_view node;
  std::string extra;
  std::string_view motor;
};

struct TelemetryTomlOptions {
  bool include_studio = true;
  std::string_view pose_topic;
  std::string_view dashboard;
  std::vector<SubsystemToml> subsystems;
  std::string telemetry_keys;
  std::string trailing;
};

std::string TelemetryToml(const TelemetryTomlOptions& opts = {});

SubsystemToml Sub(std::string_view name, std::string_view node = "",
                  std::string_view motor = "", std::string extra = {});

// Builds a flat reflection schema for a struct of `count` doubles, each field
// named with `name_bytes` characters.
std::string MakeDoubleStructSchema(std::string_view object_name,
                                   std::size_t count, std::size_t name_bytes);

void ExpectZeroChassis(const Talos::Telemetry::Frame* frame);

// Test node that publishes schemas with nested structs, arrays, enums, bools.
class ShapesNode {
 public:
  explicit ShapesNode(talos::Node& node)
      : mixed_{node.publish<schema_test::Mixed>("/demo/state")},
        arrays_{node.publish<schema_test::Arrays>("/demo/status")} {}

  talos::Publisher<schema_test::Mixed> mixed_;
  talos::Publisher<schema_test::Arrays> arrays_;
};

// Test node that publishes the MuJoCo gateway's game pieces.
class PiecesNode {
 public:
  explicit PiecesNode(talos::Node& node)
      : pieces_{node.publish<::sim::GamePieces>(::sim::topics::kPieces)} {}

  talos::Publisher<::sim::GamePieces> pieces_;
};

// Test node that publishes PoseEstimate.
class EstimatorNode {
 public:
  explicit EstimatorNode(talos::Node& node)
      : pose_{node.publish<::geometry::PoseEstimate>("/pose_estimator/state")} {
  }

  talos::Publisher<::geometry::PoseEstimate> pose_;
};

// Test node that publishes hardware driver station packet.
class HardwareNode {
 public:
  explicit HardwareNode(talos::Node& node)
      : ds_{node.publish<hardware::Packet>("/hw/state/driver_station")},
        raw_{node.publish<hardware::Packet>("/hw/state")} {}

  talos::Publisher<hardware::Packet> ds_;
  talos::Publisher<hardware::Packet> raw_;
};

// Test node whose status carries an alert of each level (schema_test.Alerts).
class AlertsNode {
 public:
  explicit AlertsNode(talos::Node& node)
      : status_{node.publish<schema_test::Alerts>("/shooter/status")} {}

  talos::Publisher<schema_test::Alerts> status_;
};

inline constexpr std::string_view kAlertsConfig = R"(
[robot]
period_us = 10000

[studio]
topic = "/talos/telemetry"

[subsystems.shooter]
node = "//shooter:node"

[subsystems.shooter.motors.m]
can_id = 1

[subsystems.demo]
node = "//demo:node"

[subsystems.autonomous]
node = "//autonomous:node"
routines = ["preload", "none", "taxi"]

[subsystems.telemetry]
node = "//talOS/telemetry:node"
stale_timeout_us = 50000

[[subsystems.telemetry.labels]]
channel = "shooter/status/routine_index"
from = "autonomous.routines"
)";

struct FrameHolder {
  std::vector<std::byte> bytes;

  const Talos::Telemetry::Frame* get() const;

  const Talos::Telemetry::Frame* operator->() const { return get(); }
  explicit operator const Talos::Telemetry::Frame*() const { return get(); }
  bool operator==(std::nullptr_t) const { return get() == nullptr; }
  bool operator!=(std::nullptr_t) const { return get() != nullptr; }
};

FrameHolder LatestFrame(const testing::Sim& sim, std::string_view topic);

std::map<std::string, const ChannelDef*> DictionaryMap(
    const Telemetry& telemetry);

// The raw samples one value page carries, by channel name. A keyframe page
// carries every present channel of a single-page tick; absent ones are missing.
std::map<std::string, std::uint64_t> DecodeRaw(
    const Telemetry& telemetry, const Talos::Telemetry::Frame* frame);

// The same samples as numbers, read per channel kind.
std::map<std::string, double> DecodeChannels(
    const Telemetry& telemetry, const Talos::Telemetry::Frame* frame);

std::map<std::string, double> DecodeChannels(const Telemetry& telemetry,
                                             const FrameHolder& holder);

}  // namespace talos::telemetry::test_support
