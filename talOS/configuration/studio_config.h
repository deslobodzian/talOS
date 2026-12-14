#pragma once

// `[studio]` table configuration for Studio's host-side bridge and dashboard.
// Zero TOML or hardware dependencies so Studio and launcher helpers can depend
// on StudioConfig without pulling toml.hpp or hardware/config.h.

#include <cstdint>
#include <string>

namespace talos::config {

// Sim-session viewer. Studio's bridge is a host-side process, not a robot
// node, so it is not a subsystem; this table carries what the launcher
// needs to start and supervise it in sim sessions. `topic` is the topic it
// watches, the telemetry node's byte topic (/talos/telemetry).
struct StudioConfig {
  std::string bridge{"//studio/bridge:studio_bridge"};
  uint16_t http_port{5800};
  uint16_t max_clients{4};
  // Relative to the launcher's working directory; a bundle that carries
  // Studio serves its own webroot unless this is absolute
  // (EffectiveStudioWebroot in talOS/launcher/roster.h).
  std::string webroot{"bazel-bin/studio/dist"};
  std::string topic{"/talos/telemetry"};
  std::string pose_topic;
  // The driver dashboard's layout file (talOS/telemetry:dashboard_layout),
  // resolved against the file that set `dashboard` (in a config parsed
  // from a string, the working directory); empty when unset. Config load
  // refused a file that does not exist.
  std::string dashboard;
  // Optional path to a field 3D model (.glb) served by studio_bridge at
  // /field.glb for Studio's 3D viewport (REQ-DEV-56). Empty when unset;
  // existence is checked when served rather than at config parse time.
  std::string field_glb;
  // Optional path to a robot 3D model (.glb) served by studio_bridge at
  // /robot.glb for Studio's 3D viewport (REQ-DEV-56). Empty when unset;
  // existence is checked when served rather than at config parse time.
  std::string robot_glb;
  // Opt-in disabled-only write endpoints on studio_bridge (/drive Auto
  // Selector and live PID/param tuning; REQ-SAFE-35, REQ-SAFE-49). Default
  // false keeps studio_bridge strictly read-only.
  bool allow_disabled_writes{false};
};

}  // namespace talos::config
