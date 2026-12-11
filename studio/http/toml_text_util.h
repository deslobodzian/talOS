#pragma once

// Shared zero-dependency TOML line-level text utilities used by
// `studio/auto/auto_toml.cc` and `studio/bridge/toml_patch*.cc`
// (REQ-SAFE-35, REQ-SAFE-49).

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace studio::http {

// Lowercases ASCII letters ('A'-'Z' -> 'a'-'z'), leaving other bytes intact.
std::string AsciiLowerCopy(std::string_view text);

// Trims leading/trailing spaces, tabs, and carriage returns without allocating.
std::string_view TrimAsciiView(std::string_view sv) noexcept;

// Returns the index of the first unquoted `target` outside `#` comments (or
// `#` itself when `target == '#'`), or `std::string_view::npos`.
std::size_t FindUnquotedChar(std::string_view line, char target) noexcept;

// Extracts any trailing unquoted `# ...` comment (including preceding spaces
// or tabs) from `line`, or returns empty string if none.
std::string ExtractInlineCommentSuffix(std::string_view line);

// Strips an unquoted `# ...` inline comment from a TOML line and trims
// surrounding spaces, tabs, and carriage returns.
std::string_view StripTomlLineComment(std::string_view line) noexcept;

// Returns true when `line` (ignoring comments/whitespace) is a `[...]` or
// `[[...]]` TOML table header.
bool IsTableHeaderLine(std::string_view line) noexcept;

// Splits `text` on `\n`, stripping trailing `\r` from each line. When
// `had_trailing_newline` is non-null, writes whether `text` ended with `\n`.
std::vector<std::string> SplitLines(std::string_view text,
                                    bool* had_trailing_newline = nullptr);

// Joins `lines` with `\n`, appending a trailing `\n` when `trailing_newline`
// is true and `lines` is non-empty.
std::string JoinLines(std::span<const std::string> lines,
                      bool trailing_newline = true);

}  // namespace studio::http
