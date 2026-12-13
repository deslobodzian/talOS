#pragma once

// WebSocket Origin validation for studio_bridge: delegates to the unified
// authority/origin validator in studio/http/loopback.h, requiring a single
// http:// or https:// Origin whose host matches the request's Host (or is a
// loopback name: localhost, 127.0.0.1, [::1]), rejecting cross-origin browser
// hijacks while allowing non-browser clients that omit Origin.

#include <string_view>

#include "studio/http/loopback.h"

namespace studio {

// Whether a present WebSocket `Origin` header is allowed for a request carrying
// `host`. Callers must handle absent Origin (allowed for non-browser clients)
// and duplicate Origin/Host headers (rejected) before calling this.
inline bool AllowedWebSocketOrigin(std::string_view origin,
                                   std::string_view host) {
  return studio::http::IsAllowedLoopbackOrigin(
      origin, studio::http::LoopbackOriginPolicy{
                  .allow_https = true,
                  .allow_default_port = true,
                  .matching_host = host,
              });
}

}  // namespace studio
