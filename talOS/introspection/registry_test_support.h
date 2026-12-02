#pragma once

// Fixtures shared by the registry's tests (registry_test.cc, and
// registry_real_clock_test.cc, the reporter's cases that wait on its thread
// in real time): a per-test registry segment and the schema of the raw
// 8-byte test topics.

#include <gtest/gtest.h>
#include <unistd.h>

#include <string>
#include <string_view>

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

class Registry : public ::testing::Test {
 protected:
  void SetUp() override { RegistryMapping::unlink(path_); }
  void TearDown() override { RegistryMapping::unlink(path_); }

  std::string path_ = temp_registry("reg");
};

}  // namespace talos::introspect::registry_test
