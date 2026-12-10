#pragma once

// Package-private JSON parsing, SAX duplicate-key/nesting-depth/error-location
// helpers, field readers, integer version checks, and binary file loading
// shared by `choreo.cc` and `spatial_path_json.cc`. Not part of the public
// `//frc/trajectory` header surface.

#include <cstddef>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace frc::trajectory::detail {

using Json = nlohmann::json;

// Maximum JSON container nesting depth accepted before rejecting to bound
// memory and prevent recursive stack overflow.
inline constexpr std::size_t kMaxJsonNestingDepth = 64;

// Maximum error message length after "<source>: " (README "Choreo files").
inline constexpr std::size_t kMaxJsonProblemBytes = 200;

// Maximum echoed key or string value length inside error messages.
inline constexpr std::size_t kMaxJsonEchoBytes = 64;

// A problem with the file's content; the message names the JSON location.
class FormatError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Formats "<source>: <problem>", truncating `<problem>` with "..." to at most
// `kMaxJsonProblemBytes`.
std::string FormatJsonError(std::string_view source, std::string_view problem);

// "<where>.<key>: <problem>".
FormatError FieldError(std::string_view where, const char* key,
                       std::string_view problem);

// `where` is a string_view, not a std::string, so call sites passing a literal
// create no temporary for the returned reference to outlive (GCC's
// -Wdangling-reference).
const Json& Member(const Json& object, const char* key, std::string_view where);
const Json& Object(const Json& object, const char* key, std::string_view where);
const Json& Array(const Json& object, const char* key, std::string_view where);

// Reads a required or optional finite floating-point number; throws
// FormatError if missing (required), non-numeric, or non-finite.
double FiniteNumber(const Json& object, const char* key,
                    std::string_view where);
std::optional<double> OptionalFiniteNumber(const Json& object, const char* key,
                                           std::string_view where);

// Validates `root["version"]` is an integer in `[min_version, max_version]`.
void CheckIntegerVersion(const Json& root, int min_version, int max_version,
                         std::string_view format_name);

// Parses `json` strictly: runs a SAX pass enforcing no duplicate object keys,
// finite numeric values, and nesting depth <= `kMaxJsonNestingDepth`, locates
// syntax/overflow errors with line/column numbers without echoing huge tokens,
// and verifies the root value is a JSON object. Throws FormatError on failure.
Json ParseJsonObjectStrict(std::string_view json);

// Reads a file in binary mode into a string; throws FormatError on open or
// read failure.
std::string ReadFileText(const std::filesystem::path& path);

}  // namespace frc::trajectory::detail
