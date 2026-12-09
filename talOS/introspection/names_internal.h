#pragma once

// Package-private helpers shared by names.cc and names_lint.cc.

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

namespace talos::introspect::naming::detail {

template <std::size_t N>
bool OneOf(const std::string_view (&set)[N], std::string_view value) {
  return std::find(std::begin(set), std::end(set), value) != std::end(set);
}

std::vector<std::string_view> Segments(std::string_view topic);

// Unchecked: LintGraph names a policy lane even when it would be malformed.
std::string JoinTargetLane(std::string_view subsystem, std::string_view source);

}  // namespace talos::introspect::naming::detail
