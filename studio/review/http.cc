#include "studio/review/http.h"

#include "studio/http/loopback.h"

namespace studio::review {

bool AllowedHost(std::string_view host, std::uint16_t port) {
  return studio::http::AllowedHost(host, port);
}

std::string AllowedOrigin(std::string_view origin) {
  return studio::http::AllowedOrigin(origin);
}

Response StaticFile(const std::filesystem::path& root, std::string_view url) {
  return studio::http::StaticFile(root, url);
}

}  // namespace studio::review
