#pragma once

// Strict numeric CLI flag parsers shared across binaries (launcher, bridge,
// simulator, Studio). Zero TOML or hardware dependencies.

#include <cstdint>
#include <string_view>

namespace talos::config {

// A port flag's value: a decimal integer in [1, 65535] (or [0, 65535] when
// `allow_zero` is true, for `--studio-http-port 0`), else
// std::invalid_argument naming `flag` (std::stoi would accept "5802x" and a
// uint16_t cast would wrap 70000 to 4464).
uint16_t ParsePortFlag(std::string_view flag, std::string_view value,
                       bool allow_zero = false);

// A decimal integer CLI flag value >= `min_value` (no leading whitespace or
// '+', no negative sign when `min_value >= 0`, no trailing characters or
// overflow), else std::invalid_argument naming `flag`.
int ParseIntFlag(std::string_view flag, std::string_view value,
                 int min_value = 0);

// An unsigned 64-bit decimal integer CLI flag value (ASCII digits only, no
// sign, whitespace, trailing characters, or overflow), else
// std::invalid_argument naming `flag`.
uint64_t ParseUint64Flag(std::string_view flag, std::string_view value);

}  // namespace talos::config
