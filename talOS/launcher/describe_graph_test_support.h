#pragma once

// Stub binaries and finding lookups shared by the describe-graph tests that
// fork them (describe_graph_process_test, and describe_graph_studio_probe_test,
// the Studio probe's grace on the real clock).

#include <gtest/gtest.h>
#include <sys/stat.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/roster.h"

namespace talos::launcher::testing {

inline void WriteExecutableStub(const std::filesystem::path& path,
                                std::string_view script) {
  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  ASSERT_TRUE(out.is_open()) << path;
  out << script;
  out.close();
  ASSERT_EQ(::chmod(path.c_str(), 0755), 0) << path;
}

// A stub at `dir`/`file` that runs `before`, then answers --describe as
// `name` of `target`, declaring `sources`.
inline std::string DescribingStubAt(
    const std::filesystem::path& dir, std::string_view file, std::string name,
    std::string target, std::string_view before = "",
    std::vector<naming::SourceShape> sources = {}) {
  introspect::Description description;
  description.name = std::move(name);
  description.target = std::move(target);
  description.sources = std::move(sources);
  const std::filesystem::path path = dir / file;
  WriteExecutableStub(path, "#!/bin/sh\n" + std::string{before} +
                                "cat <<'TALOS_DESCRIBE'\n" +
                                introspect::DescribeToJson(description) +
                                "TALOS_DESCRIBE\nexit 0\n");
  return path.string();
}

inline NodeSpec StubSpec(std::string name, std::string target,
                         std::string binary) {
  NodeSpec spec;
  spec.name = std::move(name);
  spec.target = std::move(target);
  spec.binary_path = std::move(binary);
  return spec;
}

// The finding about `subject` whose message contains `text`, if any.
inline const naming::Diagnostic* FindingAbout(
    const std::vector<naming::Diagnostic>& diagnostics,
    std::string_view subject, std::string_view text) {
  const auto it = std::find_if(
      diagnostics.begin(), diagnostics.end(), [&](const auto& diagnostic) {
        return diagnostic.subject == subject &&
               diagnostic.message.find(text) != std::string::npos;
      });
  return it == diagnostics.end() ? nullptr : &*it;
}

}  // namespace talos::launcher::testing
