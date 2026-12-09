#pragma once

// Package-private helpers and bit-layout invariants shared between
// talOS/rtms/rtms_lifecycle.cc and talOS/rtms/rtms.cc. Kept in `srcs` only.

#include <cstdint>
#include <string>

#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/rtms_layout.h"

namespace talos::rtms_detail {

inline constexpr std::int64_t kNanosPerSecond = 1'000'000'000LL;
inline constexpr unsigned kReaderStateBits = 2;
inline constexpr std::uint64_t kReaderStateMask =
    (std::uint64_t{1} << kReaderStateBits) - 1;

// The segment records the writer's owner, closing claimant, and each reader
// slot's claimant as a 62-bit process word (process_liveness.h): pid, start
// time, and pid namespace. A closing lifetime word leaves two high flag bits;
// a reader state word holds its two ReaderState bits below the process word.
static_assert(kProcessPidBits + kProcessStartBits + kProcessNamespaceBits == 62,
              "a closing segment's claimant word fits below kLifetimeClosing");
static_assert(kProcessPidBits + kProcessStartBits + kProcessNamespaceBits +
                  kReaderStateBits ==
              64);

std::uint64_t OwnPid();
std::uint64_t ForkGeneration();
std::uint64_t RegisterForkGeneration();
std::uint64_t OwnProcess();
bool ProcessAlive(std::uint64_t word);
std::uint64_t ReaderWord(ReaderState state);
void ClaimWriter(RTMSHeader& header, const std::string& path);

}  // namespace talos::rtms_detail
