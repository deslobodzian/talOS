#pragma once

// Fixtures shared by RTMS's tests (test.cc, and rtms_multi_reader_test.cc,
// one writer and four reader threads on separate mappings): the schema
// identity, a per-process topic path, the reliable sequence options and a
// test message's bytes.

#include <unistd.h>

#include <cstddef>
#include <span>
#include <string>
#include <string_view>

#include "talOS/rtms/rtms.h"
#include "talOS/rtms/test_message_generated.h"
#include "talOS/schema/identity.h"

namespace talos::rtms_test {

// The schema identity every queue of these tests uses.
inline const talos::schema::Identity kSchema{"Message.TestMessage", 0x5157};

inline std::string make_test_path(std::string_view test_name) {
  return "/rtms_" + std::string{test_name} + "_" + std::to_string(::getpid());
}

inline RTMSOptions sequence_options() {
  return RTMSOptions{
      .overflow_policy = OverflowPolicy::DROP_NEWEST,
      .read_mode = ReadMode::SEQUENCE,
  };
}

inline std::span<const std::byte> BytesOf(const Message::TestMessage& message) {
  return std::as_bytes(std::span<const Message::TestMessage, 1>{&message, 1});
}

}  // namespace talos::rtms_test
