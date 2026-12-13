#pragma once

#include "protocol/socket_retry.h"

// Non-blocking UDP socket open/reopen cadence and send-error spell tracker for
// the RoboRIO loop, shared with the main processor's bridge in
// talOS/protocol/socket_retry.h.
namespace talos::rio {

using SocketRetry = protocol::SocketRetry;

}  // namespace talos::rio
