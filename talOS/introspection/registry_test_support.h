#pragma once

// Fixtures shared by the registry's tests (registry_test.cc;
// registry_real_clock_test.cc, the reporter's cases that wait on its thread
// in real time; registry_process_test.cc, the cases with child processes): a
// per-test registry segment, the schema of the raw 8-byte test topics and a
// node's manifest.

#include <gtest/gtest.h>
#include <unistd.h>

#include <string>
#include <string_view>

#include "talOS/events/manifest.h"
#include "talOS/introspection/registry.h"
#include "talOS/schema/identity.h"

namespace talos::introspect::registry_test {

// macOS caps shared-memory object names at 31 characters, and concurrent test
// targets must not share a segment, so every test gets a short unique name.
inline std::string temp_registry(std::string_view tag) {
  return "/tr_" + std::string{tag} + "_" + std::to_string(::getpid());
}

// The schema the raw 8-byte test topics register under.
inline const schema::Identity kCountSchema{"registry_test.Count", 0xc0};

// A node's manifest: a timer, a watcher and a sender.
inline event::Manifest sample_manifest() {
  event::Manifest manifest;
  manifest.push_back({.id = 0,
                      .kind = event::SourceKind::TIMER,
                      .name = "tick",
                      .period_ns = 5'000'000});
  manifest.push_back({.id = 1,
                      .kind = event::SourceKind::WATCHER,
                      .name = "/drivetrain/state",
                      .message_bytes = 48,
                      .alignment = 8});
  manifest.push_back({.id = 2,
                      .kind = event::SourceKind::SENDER,
                      .name = "/odometry/state",
                      .message_bytes = 64,
                      .alignment = 8});
  return manifest;
}

class Registry : public ::testing::Test {
 protected:
  void SetUp() override { RegistryMapping::unlink(path_); }
  void TearDown() override { RegistryMapping::unlink(path_); }

  std::string path_ = temp_registry("reg");
};

}  // namespace talos::introspect::registry_test
