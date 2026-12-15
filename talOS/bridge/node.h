#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

#include "bridge/bridge_status_generated.h"
#include "talOS/events/stall_guard.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/protocol/frame.h"
#include "talOS/rtms/wake.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::hardware {

namespace bridge_test {
class InProcessGateway;  // in_process_gateway.h, the bridge's own tests
}  // namespace bridge_test

// This node's identity, in one place: the registry row, the `--describe`
// output and the launcher's config all have to agree on both strings, and a
// second copy of either is a second thing to forget.
inline constexpr const char* kNodeName = "hardware_node";
inline constexpr const char* kNodeTarget = "//talOS/bridge:hardware_node";

class HardwareNode {
 public:
  explicit HardwareNode(config::RobotConfig robot_config,
                        std::string remote_ip = "127.0.0.1",
                        uint16_t remote_port = 5802, uint16_t local_port = 5803,
                        bool simulation = false, uint64_t session_id = 0,
                        std::string log_path = {}, uint64_t log_max_bytes = 0,
                        std::chrono::nanoseconds log_window = {},
                        std::string local_ip = "0.0.0.0");

  ~HardwareNode();
  HardwareNode(const HardwareNode&) = delete;
  HardwareNode& operator=(const HardwareNode&) = delete;
  HardwareNode(HardwareNode&&) = delete;
  HardwareNode& operator=(HardwareNode&&) = delete;

  bool Open();

  // One merge step at `now_us` (the bridge clock): receives waiting gateway
  // datagrams up to kReceiveBudget (Pass() further caps this to the window's
  // remaining kDatagramBudget), reads each request topic, merges, sends the
  // command when it changed or the heartbeat is due, and runs the time-driven
  // duties (clock probe, owner timeouts, /hw/status). Run() calls Pass() on
  // every wakeup; tests call Tick() or Pass() with synthetic time.
  void Tick(uint64_t now_us);

  // Earliest bridge-clock instant after a Tick(now_us) at which Tick has
  // time-driven work: the next clock probe or its retry, the completion of an
  // echoed probe (now_us itself), /hw/status, each merged owner's timeout,
  // a pending multi-owner command coalescing flush, and the command heartbeat
  // while one would be sent. A duty already due at now_us that failed to send
  // retries kRetryUs later; while the UDP socket is closed (SocketCounters),
  // probe and command give way to its reopen.
  uint64_t NextDutyUs(uint64_t now_us) const;

  // What Run() does after a Pass(): wait until `until_us` (bridge clock),
  // returning early on input unless `ignore_input`, when the CPU budget is
  // spent and the throttle poller waits through input until `until_us` (or a
  // stop signal).
  struct Wait {
    uint64_t until_us;
    bool ignore_input;
  };

  // Run()'s loop body, without its wait: resets the kCpuWindowUs CPU budget
  // window when expired, runs Tick() capped to min(kReceiveBudget, remaining
  // kDatagramBudget), updates registry liveness, and arms every request
  // subscriber's wake. Waits until now_us when input is waiting, otherwise
  // until the next duty, registry sample, liveness backstop or longest wait;
  // sleeps through input until window end (or earlier duty) once budget spent.
  Wait Pass(uint64_t now_us);

  // Passes until a stop (process::stop_requested) or, when duration_s > 0,
  // that many seconds, then sends a shutdown neutral command
  // (SendShutdownNeutral), closes waits and the UDP socket, publishes
  // introspection, marks its registry row kFlagQuiesced, flushes the packet
  // log, republishes introspection, and prints the exit summary (plus a
  // stderr warning if no State arrived). Returns 1 if the packet log failed
  // or has a gap, or if the run ended at its own duration without receiving a
  // State; else 0.
  int Run(int duration_s = 0);

  // Neutralizes every actuator, stamps it with the latest observed gateway
  // identity and sample time, and sends it to the gateway (and /hw/command if
  // open). Returns true when sent, false when no fresh ready State matching
  // config_id_ has been observed, no transport is open, or the send failed
  // (REQ-SAFE-01, REQ-SAFE-17, REQ-OPS-20).
  bool SendShutdownNeutral(uint64_t now_us);

  // Run()'s waits. OpenWaits() builds the poller and watches the UDP socket,
  // the request wake receiver and process::StopFd(); on failure it logs to
  // stderr, counts a fallback, and polls every kRetryUs instead (false).
  // CloseWaits() undoes it. Public so tests can reach the fallback.
  bool OpenWaits();
  void CloseWaits();

  // Test seams, null in production. `make_wake_receiver` overrides
  // WakeReceiver construction (to reach polling fallback); `arm_request`
  // overrides Subscriber::arm_wake in Pass() (to reach kMaxIdlePasses);
  // `send_error` and `recv_error` inject non-zero errnos before gateway UDP
  // send/receive; `before_wait` runs right before each interruptible wait in
  // Run() after every request subscriber is armed.
  struct Seams {
    WakeReceiver (*make_wake_receiver)(){nullptr};
    bool (*arm_request)(ipc::Subscriber<Packet>& subscriber){nullptr};
    int (*send_error)(){nullptr};
    int (*recv_error)(){nullptr};
    void (*before_wait)(){nullptr};
  };
  void set_seams(Seams seams);

  // Run()'s CPU budget. In each kCpuWindowUs window the loop makes at most
  // kPassBudget passes and receives at most kDatagramBudget datagrams before
  // deferring input to the window's end via the stop-aware throttle poller
  // (duties and shutdown are never delayed).
  static constexpr uint64_t kCpuWindowUs = 1'000;
  static constexpr uint64_t kPassBudget = 8;
  static constexpr uint64_t kDatagramBudget = 64;
  // Bounded coalescing window for multi-owner command merges while the gateway
  // is ready (REQ-RT-06, REQ-RT-20): staggered owner updates observing a new
  // State merge into one UDP frame as soon as all active owners report or this
  // window elapses.
  static constexpr uint64_t kCommandCoalesceWindowUs = 1'500;
  // Datagrams one Tick receives at most, so a burst delays rather than
  // stalls the merge; Run() then ticks again within the CPU budget.
  static constexpr int kReceiveBudget = 32;
  // Consecutive failed arms without read progress before waiting anyway.
  static constexpr uint32_t kMaxIdlePasses =
      event::StallGuard::kDefaultMaxStalled;

  // Run()'s wakeups, by what the loop then found: a gateway datagram, a
  // request, or a wait deadline. Read only while Run() is not running.
  struct Wakeups {
    uint64_t passes{0};          // every Pass(), immediate ones included
    uint64_t udp{0};             // woken readable; Tick received a datagram
    uint64_t request{0};         // woken readable; Tick read a request
    uint64_t deadline{0};        // the wait reached its deadline
    uint64_t throttled{0};       // passes that spent the CPU budget
    uint64_t wait_fallbacks{0};  // OpenWaits() calls that fell back to polling
    uint64_t stalled_arms{0};    // topics stopped by kMaxIdlePasses guard
  };
  const Wakeups& wakeups() const;

  // UDP socket health counters. Permanent send/receive errors close the
  // socket and reopen at most once per kReopenRetryUs (after the outage's
  // immediate first retry) until a reopened socket both sends and receives a
  // decodable gateway datagram. Read only while Run() is not running.
  struct SocketCounters {
    uint64_t send_failures{0};    // sends that failed, of either kind
    int last_send_error{0};       // errno of the last send error; 0 before
    uint64_t recv_failures{0};    // receives that failed with kSocketError
    int last_recv_error{0};       // errno of the last recv error; 0 before
    uint64_t reopens{0};          // sockets opened to replace a lost one
    uint64_t reopen_attempts{0};  // ReopenSocket() open/reopen attempts made
  };
  const SocketCounters& socket_counters() const;
  // The socket's fd, -1 while closed (tests break it through this).
  int udp_fd() const;
  static constexpr uint64_t kReopenRetryUs = 100'000;

  bool is_configured() const;
  uint64_t states_received() const;
  uint64_t commands_sent() const;
  uint64_t driver_station_packets_received() const;
  bool is_subsystem_timed_out(const std::string& name) const;
  // Owner-timeout episodes of subsystem `name` so far, as the exit summary
  // prints them; 0 for a name that owns no actuator.
  uint64_t owner_timeouts(const std::string& name) const;
  const Command& current_command() const;
  uint64_t identity_rejected() const;
  uint64_t ownership_rejected() const;
  // Bounded-heartbeat interval for unchanged merges (timeout/5, clamped to
  // [5, 20] ms).
  uint64_t heartbeat_us() const;
  // The gateway-to-node clock mapping, fed by every decoded /hw/state frame.
  // It is also the State ordering gate: a frame it ignores is dropped.
  const ClockOffsetEstimator& clock() const;
  // Bridge-clock send time of the last clock probe sent (0 before any).
  uint64_t last_probe_send_us() const;

  // The /hw/status message as of `now_us` (bridge monotonic clock, matching
  // talos::event::Poller::now() / Node::now()). Published every 20 ms.
  bridge::BridgeStatus Status(uint64_t now_us) const;

  void PushConfig(uint64_t now_us);

  // Declared node shape without opening a socket, shared memory or hardware.
  // Built from the same manifest that Open() registers.
  introspect::Description Describe();

  // Copies traffic, skipped-request, log and wake-loss counters into this
  // node's registry slot. Called from Run(); exposed for deterministic tests.
  void PublishIntrospection();

 private:
  // In-process gateway friend (in_process_gateway.h, testonly and private to
  // talOS/bridge): drives OpenTopics() and HandleGatewayFrame() and installs
  // frame_sink_ so trust_test runs without sockets.
  friend class bridge_test::InProcessGateway;

  struct FrameSink {
    void (*send)(void* context, protocol::FrameType type, uint64_t now_us,
                 std::span<const uint8_t> payload){nullptr};
    void* context{nullptr};
  };

  void OpenTopics();
  void HandleGatewayFrame(const protocol::DecodedFrame& frame, uint64_t now_us);

  struct Impl;
  // Declared before impl_ so impl_'s non-owning pointer stays valid through
  // destruction.
  FrameSink frame_sink_{};
  std::unique_ptr<Impl> impl_;
};

}  // namespace talos::hardware
