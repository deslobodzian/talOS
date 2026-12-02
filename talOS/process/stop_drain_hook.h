#pragma once

// A test seam in ConsumeStopWake's drain of the stop pipe, for
// //talOS/process:process_test only (its Bazel target is private to this
// package, so no node can include it).

namespace talos::process::detail {

// Called by ConsumeStopWake after each read(2) that took bytes from the stop
// pipe, before the next read, so a test can request a stop at an exact point
// of the drain. Null outside that test; set it only while no other thread
// can be in ConsumeStopWake.
extern void (*after_stop_drain_read)() noexcept;

}  // namespace talos::process::detail
