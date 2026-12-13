#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

// Off-loop diagnostics, phase timing, and REQ-RT-25 latency histograms for the
// RoboRIO program (see README.md).
//
// The loop thread posts fixed-size LogEvents and periodic timing/phase/latency
// window summaries into one preallocated lock-free MPMC queue (dropping events
// when full, never blocking), accumulating tick stats in plain loop-thread
// structs. A nice-19 logger thread drains every 20 ms, coalescing to <= 1
// line/s per (kind, device) and emitting 1 s fault and 10 s phase/latency
// summaries.
namespace talos::rio {

// Tick work breakdown: PhoenixBackend times backend phases via AddPhase;
// Robot.cpp brackets outer phases via BeginTick/ClosePhase (subtracting nested
// AddPhase time so all phases sum to total tick work).
enum class TickPhase : uint8_t {
  kRefresh,        // BaseStatusSignal::RefreshAll (one per CAN network)
  kDevices,        // per-device validity, lateness, and HasResetOccurred pass
  kControl,        // TalonFX SetControl for every motor (Apply or Neutral)
  kHealth,         // CAN status, battery voltage, brownout
  kOther,          // remaining backend work in Read/Apply/ApplyOutputs/Neutral
  kLink,           // socket retry, endpoint/gateway tick, State + DS send
  kDriverStation,  // DriverStationReader::Read + mode generation + DS encode
  kLoop,           // LoopConsole, watchdog beat, companion report, persister
  kCount,
};

// "[<seconds>.<milliseconds>] ", the prefix of this program's own console
// lines and Driver Station messages: `steady_us` on the steady clock, the
// gateway's clock (State's sample_time_us), which on Linux counts from kernel
// boot.
std::string ConsoleTime(uint64_t steady_us);

// The same prefix in a caller's buffer, NUL-terminated, for a thread that
// must not allocate (the loop watchdog's).
inline constexpr std::size_t kConsoleTimeSize = 32;
void FormatConsoleTime(uint64_t steady_us, char (&out)[kConsoleTimeSize]);

enum class LogKind : uint8_t {
  kMotorFault,      // FaultField (faults and limits) changed: value,
                    // previous, motion sample
  kMotorFeedback,   // motion feedback valid/invalid (flag = valid)
  kSensorFeedback,  // CAN sensor feedback valid/invalid (flag = valid)
  // Feedback four status periods old, or younger again (flag = late;
  // value = the spell's oldest age, previous = the threshold, both in us).
  kMotorFeedbackLate,
  kSensorFeedbackLate,
  kMotorFaultMask,  // faulted-motor mask changed: value, previous
  kBrownout,        // flag = active, a = battery volts
  kApplyControl,    // control send failed/recovered (flag = failed)
  kNeutralSend,     // NeutralOut send failing/recovered (flag = failed)
  kDeviceReset,     // device reset latched (flag = sensor, value = 1 for led)
  kCanBusStatus,    // text only; index = bus * 2 + (recovered ? 1 : 0)
  kMessage,         // text only; index is a RioMessage (below)
  kCount,
};

// Copied by value into the queue: no pointer here may own memory. The
// status strings are the vendor library's static names (StatusCode::GetName)
// or string literals.
struct LogEvent {
  LogKind kind{LogKind::kMessage};
  // Device slot (motor or sensor index); with kind, the rate-limit key.
  uint16_t index{0};
  uint16_t id{0};
  int32_t can_id{0};
  bool flag{false};
  uint32_t value{0};
  uint32_t previous{0};
  uint32_t age_us{0};
  uint32_t age2_us{0};
  const char* status{nullptr};
  const char* status2{nullptr};
  double a{0.0}, b{0.0}, c{0.0}, d{0.0};
  double limit1{0.0}, limit2{0.0};
  char name[32]{};
  char bus[16]{};
  char text[160]{};

  // Bounded copies (truncating), for the loop thread: no allocation.
  void SetName(std::string_view value);
  void SetBus(std::string_view value);
  void SetText(std::string_view value);
};

class RioLog {
 public:
  using Sink = std::function<void(std::string_view line)>;
  static constexpr std::size_t kCapacity = 256;
  static constexpr uint64_t kWindowUs = 1'000'000;
  static constexpr std::size_t kKeysPerKind = 48;

  // Default sink is stderr (prefixed with ConsoleTime), called only from
  // Drain()/Flush() (the logger thread once started).
  explicit RioLog(Sink sink = {});
  ~RioLog();
  RioLog(const RioLog&) = delete;
  RioLog& operator=(const RioLog&) = delete;

  // Thread-safe, lock-free, zero-alloc; returns false (increments dropped())
  // when full.
  bool Post(const LogEvent& event);

  // Single-writer loop thread: records tick interval/duration (overrun >
  // period_us; late > 1.5 periods) and folds the tick's phases into the window.
  void RecordTick(uint64_t interval_us, uint64_t duration_us,
                  uint64_t period_us);

  // Loop-thread phase accounting: BeginTick starts the tick, AddPhase records
  // nested backend time, ClosePhase attributes delta minus nested AddPhase.
  void AddPhase(TickPhase phase, uint64_t duration_ns);
  void BeginTick(uint64_t now_ns);
  void ClosePhase(TickPhase phase, uint64_t now_ns);
  void SetTickDevices(std::size_t motors, std::size_t sensors);
  static constexpr uint64_t kPhaseWindowUs = 10'000'000;

  // Loop thread (REQ-RT-25): records drained command observation age and sent
  // DS snapshot refresh age (folded into the window at RecordTick). Ignores
  // ages >= 2^63 us (unsigned wrap / corrupt future stamp).
  void RecordCommandAge(uint64_t age_us, bool accepted);
  void RecordDriverStationAge(uint64_t age_us);
  static constexpr std::size_t kLatencyBuckets = 512;
  static constexpr uint64_t kLatencyBucketUs = 100;

  // Starts the nice-19 logger thread (20 ms drain). Stop() flushes and joins.
  // Precondition: all loop-thread Record*/Phase/Age calls must happen-before
  // Stop() (e.g. loop thread calls Stop() after exiting).
  void Start();
  void Stop();

  // Drains queued events and emits due lines; Flush also emits pending windows.
  void Drain(uint64_t now_us);
  void Flush(uint64_t now_us);

  uint64_t dropped() const;
  uint64_t overrun_count() const;
  uint64_t late_tick_count() const;
  // The longest work and interval since the last summary.
  uint64_t max_tick_us() const;
  uint64_t max_interval_us() const;

  // Decode a TalonFX FaultField (SPN 0x34c, frame 0xad).
  static std::string DecodeTalonFaultBits(uint32_t fault_flags);
  static std::string Format(const LogEvent& event);
  // Writes ConsoleTime(steady_us) + line to `stream` using a stack buffer so
  // the default sink allocates nothing.
  static void WriteConsoleLine(uint64_t steady_us, std::string_view line,
                               std::FILE* stream) noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// The index (rate-limit key) of every LogKind::kMessage line, one per kind of
// line, so the logger never coalesces one line into another's. Every poster
// of a kMessage takes its index from here: a new line takes a free entry or
// one appended at the end. The values count up from 0 with no gaps, so no
// two entries share an index; the static_asserts below pin each to the value
// it has always had.
enum RioMessage : uint16_t {
  kConfigureFailedMessage,         // PhoenixBackend.cpp: configure failure
  kSocketMessage,                  // SocketLinkTick.h: socket open failed
  kPersistMessage,                 // Robot.cpp: saved configuration
  kSocketOpenMessage,              // SocketLinkTick.h: open after failures
  kSocketLostMessage,              // SocketLinkTick.h: socket lost
  kSocketReplacedMessage,          // SocketLinkTick.h: socket replaced
  kSocketSendMessage,              // SocketLinkTick.h: send failing
  kFreeMessage7,                   // unused
  kCanBusReaderMessage,            // PhoenixBackend.cpp: CAN bus reader
  kCommandExpiryMessage,           // LoopConsole: command expiry
  kConfigRefusedMessage,           // LoopConsole: configuration refused
  kWatchdogReportsDroppedMessage,  // LoopConsole: watchdog reports dropped
  kSocketWouldBlockMessage,        // LoopConsole: send would block
  kRestoreFailedMessage,        // PhoenixBackendRecovery.cpp: restore failure
  kSocketSendRecoveredMessage,  // SocketLinkTick.h: sending again
  kFreeMessage15,               // unused
  // PhoenixBackendRecovery.cpp: a Pro licence refusal, one key per motor slot,
  // from here to kRioMessageEnd.
  kProLicenceRefusedMessage,
  kRioMessageEnd = kProLicenceRefusedMessage + 20,
};
static_assert(kRioMessageEnd <= RioLog::kKeysPerKind);
static_assert(kConfigureFailedMessage == 0 && kSocketMessage == 1 &&
              kPersistMessage == 2 && kSocketOpenMessage == 3 &&
              kSocketLostMessage == 4 && kSocketReplacedMessage == 5 &&
              kSocketSendMessage == 6 && kCanBusReaderMessage == 8 &&
              kCommandExpiryMessage == 9 && kConfigRefusedMessage == 10 &&
              kWatchdogReportsDroppedMessage == 11 &&
              kSocketWouldBlockMessage == 12 && kRestoreFailedMessage == 13 &&
              kSocketSendRecoveredMessage == 14 &&
              kProLicenceRefusedMessage == 16);

}  // namespace talos::rio
