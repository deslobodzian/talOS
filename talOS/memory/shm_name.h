#pragma once

#include <string>
#include <string_view>

// The name a topic gets in the operating system's shared-memory namespace.
//
// POSIX defines the portable form of an shm name as an initial slash followed
// by characters "none of which are slashes", and glibc enforces exactly that:
// shm_open returns EINVAL on an interior slash. macOS keeps shm names in a flat
// kernel namespace and accepts them, so a slashed topic works there and fails
// in CI. Every talOS topic has two or three segments (talOS/NAMING.md), so the
// mapping is not an edge case -- it is on the path of every topic in the robot.
//
// The separator is '.' rather than '_' because the mapping has to be
// injective. Topic segments may contain underscores -- `driver_station`,
// `operator_interface` -- so mapping the slash to '_' makes
// `/hw/state/driver_station` and `/hw/state_driver/station` the same segment
// name, which silently joins two unrelated streams. That is a worse failure
// than either topic refusing to open. The grammar allows no '.' inside a
// segment, so '.' cannot collide, and it costs nothing: '.' is an ordinary
// character in /dev/shm, and the mapping preserves length so the 30-character
// cap keeps meaning the same thing on both sides.
//
// Public because anything that opens a segment directly -- RTMS's unlink of a
// closing segment, a test, a tool listing /dev/shm -- needs this name and not
// the topic.
std::string ShmObjectName(std::string_view topic, std::string_view ns);

// Cache once: children inherit the same test/session namespace, while normal
// production processes retain the readable, unnamespaced POSIX names.
std::string ShmObjectName(std::string_view topic);
