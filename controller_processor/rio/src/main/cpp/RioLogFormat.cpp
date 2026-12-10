#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>

#include "RioLog.h"
#include "hardware/messages.h"

namespace talos::rio {
namespace {

constexpr uint64_t kUsPerS = 1'000'000;
constexpr uint64_t kUsPerMs = 1'000;
constexpr uint64_t kMsPerS = 1'000;
constexpr std::size_t kConsoleLineBufferBytes = 2048;
constexpr unsigned kFaultBitCount = 32;

template <std::size_t N>
void CopyBounded(char (&out)[N], std::string_view value) {
  const std::size_t n = std::min(value.size(), N - 1);
  std::memcpy(out, value.data(), n);
  out[n] = '\0';
}

const char* Or(const char* value, const char* fallback) {
  return value ? value : fallback;
}

}  // namespace

void FormatConsoleTime(uint64_t steady_us, char (&out)[kConsoleTimeSize]) {
  std::snprintf(
      out, sizeof(out), "[%llu.%03llu] ",
      static_cast<unsigned long long>(steady_us / kUsPerS),
      static_cast<unsigned long long>(steady_us / kUsPerMs % kMsPerS));
}

std::string ConsoleTime(uint64_t steady_us) {
  char text[kConsoleTimeSize];
  FormatConsoleTime(steady_us, text);
  return text;
}

void LogEvent::SetName(std::string_view value) { CopyBounded(name, value); }
void LogEvent::SetBus(std::string_view value) { CopyBounded(bus, value); }
void LogEvent::SetText(std::string_view value) { CopyBounded(text, value); }

void RioLog::WriteConsoleLine(uint64_t steady_us, std::string_view line,
                              std::FILE* stream) noexcept {
  // One write, so another thread's console line cannot split it, formatted on
  // the stack so the low-priority logger thread does not allocate here.
  char prefix[kConsoleTimeSize];
  FormatConsoleTime(steady_us, prefix);
  const std::size_t prefix_len = std::strlen(prefix);
  char buffer[kConsoleLineBufferBytes];
  if (prefix_len + line.size() <= sizeof(buffer)) {
    std::copy_n(prefix, prefix_len, buffer);
    if (!line.empty()) {
      std::copy_n(line.data(), line.size(), buffer + prefix_len);
    }
    std::fwrite(buffer, 1, prefix_len + line.size(), stream);
  } else {
    std::fwrite(prefix, 1, prefix_len, stream);
    std::fwrite(line.data(), 1, line.size(), stream);
  }
  std::fflush(stream);
}

std::string RioLog::DecodeTalonFaultBits(uint32_t fault_flags) {
  if (fault_flags == 0) return "none";
  // Phoenix 6 TalonFX FaultField, SPN 0x34c / CAN frame 0xad.
  static constexpr std::array<const char*, kFaultBitCount> names{
      "Hardware (hardware fault occurred)",
      "ProcTemp (processor temperature exceeded limit)",
      "DeviceTemp (device temperature exceeded limit)",
      "Undervoltage (supply voltage near brownout)",
      "BootDuringEnable (booted while enabled)",
      "UnlicensedFeatureInUse (unlicensed feature in use)",
      "StaticBrakeDisabled (static brake momentarily disabled)",
      "UsingFusedCANcoderWhileUnlicensed (fused CANcoder requires Pro)",
      "SupplyCurrLimit (supply current limit active)",
      "StatorCurrLimit (stator current limit active)",
      "FusedSensorOutOfSync (remote fused sensor out of sync)",
      "RemoteSensorDataInvalid (remote sensor data invalid)",
      "MissingHardLimitRemote (remote hard limit device missing)",
      "MissingSoftLimitRemote (remote soft limit device missing)",
      "ForwardSoftLimit (forward soft limit asserted)",
      "ReverseSoftLimit (reverse soft limit asserted)",
      "ForwardHardLimit (forward hard limit asserted)",
      "ReverseHardLimit (reverse hard limit asserted)",
      "OverSupplyV (supply voltage exceeded rating)",
      "UnstableSupplyV (supply voltage unstable)",
      "RemoteSensorPosOverflow (remote sensor position overflowed)",
      "MissingDifferentialFX (differential TalonFX missing)",
      "RemoteSensorReset (remote sensor reset)",
      "BridgeBrownout (bridge disabled due to supply voltage)",
      nullptr,
      "RotorFault1 (rotor fault 1)",
      "RotorFault2 (rotor fault 2)",
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      nullptr};
  std::string faults;
  for (unsigned bit = 0; bit < names.size(); ++bit) {
    if ((fault_flags & (uint32_t{1} << bit)) == 0) continue;
    if (!faults.empty()) faults += ", ";
    if (names[bit]) {
      faults += names[bit];
    } else {
      faults += "UnknownBit" + std::to_string(bit);
    }
  }
  return faults;
}

std::string RioLog::Format(const LogEvent& e) {
  std::ostringstream out;
  switch (e.kind) {
    case LogKind::kMotorFault: {
      // A limit or current limiter acting as configured is reported as a
      // limit, never as a fault (hardware::kMotorNotFaultFlags).
      constexpr uint32_t kLimits = hardware::kMotorNotFaultFlags;
      const uint32_t raised = e.value & ~e.previous;
      const uint32_t cleared = e.previous & ~e.value;
      out << "[phoenix] motor " << e.name << " (mask_bit=" << e.index
          << ", id=" << e.id << ", bus=" << e.bus << ", can_id=" << e.can_id
          << ") flags=0x" << std::hex << e.value << " (was 0x" << e.previous
          << ")" << std::dec;
      const auto changed = [&out](const char* label, uint32_t bits) {
        if (bits != 0)
          out << " " << label << "=[" << DecodeTalonFaultBits(bits) << "]";
      };
      changed("fault raised", raised & ~kLimits);
      changed("fault cleared", cleared & ~kLimits);
      changed("limit raised", raised & kLimits);
      changed("limit cleared", cleared & kLimits);
      out << " faults=[" << DecodeTalonFaultBits(e.value & ~kLimits) << "]"
          << " limits=[" << DecodeTalonFaultBits(e.value & kLimits) << "]"
          << " pos=" << e.a << " rot vel=" << e.b << " rps V=" << e.c
          << "V I=" << e.d << "A (limits: supply=" << e.limit1
          << "A stator=" << e.limit2 << "A)";
      break;
    }
    case LogKind::kMotorFeedback:
    case LogKind::kSensorFeedback:
      out << "[phoenix] "
          << (e.kind == LogKind::kMotorFeedback ? "motor" : "sensor") << " "
          << e.name << " (id=" << e.id << ", bus=" << e.bus
          << ", can_id=" << e.can_id << ") feedback "
          << (e.flag ? "RECOVERED" : "INVALID")
          << " (position_status=" << Or(e.status, "?")
          << ", velocity_status=" << Or(e.status2, "?")
          << ", position_age_us=" << e.age_us
          << ", velocity_age_us=" << e.age2_us << ")";
      break;
    case LogKind::kMotorFeedbackLate:
    case LogKind::kSensorFeedbackLate:
      out << "[phoenix] "
          << (e.kind == LogKind::kMotorFeedbackLate ? "motor" : "sensor") << " "
          << e.name << " (id=" << e.id << ", bus=" << e.bus
          << ", can_id=" << e.can_id << ") feedback ";
      if (e.flag) {
        out << "LATE (position_age_us=" << e.age_us
            << ", velocity_age_us=" << e.age2_us << ", late from " << e.previous
            << " us, four status periods";
      } else {
        out << "ON TIME (peak_age_us=" << e.value;
      }
      out << ", position_status=" << Or(e.status, "?")
          << ", velocity_status=" << Or(e.status2, "?") << ")";
      break;
    case LogKind::kMotorFaultMask:
      out << "[phoenix] motor_fault_mask changed: 0x" << std::hex << e.previous
          << " -> 0x" << e.value << std::dec << " (faulted motor slots:";
      if (e.value == 0) out << " none";
      for (unsigned bit = 0; bit < kFaultBitCount; ++bit)
        if (e.value & (uint32_t{1} << bit)) out << " " << bit;
      out << ")";
      break;
    case LogKind::kBrownout:
      out << "[phoenix] power brownout " << (e.flag ? "ACTIVE" : "CLEARED")
          << " (battery_v=" << e.a << "V)";
      break;
    case LogKind::kApplyControl:
      out << "[phoenix] apply control " << (e.flag ? "failed" : "recovered")
          << " on motor " << e.name << " (can_id=" << e.can_id
          << "): " << Or(e.status, "?")
          << (e.flag ? "; neutralizing only this motor" : "");
      break;
    case LogKind::kNeutralSend:
      out << "[phoenix] neutral send " << (e.flag ? "failing" : "recovered")
          << " on motor " << e.name << " (can_id=" << e.can_id
          << "): " << Or(e.status, "?");
      break;
    case LogKind::kDeviceReset:
      out << "[phoenix] device reset detected: "
          << (e.flag ? "sensor " : (e.value == 1 ? "led " : "motor ")) << e.name
          << " (id=" << e.id << ", bus=" << e.bus << ", can_id=" << e.can_id
          << ")";
      break;
    case LogKind::kCanBusStatus:
    case LogKind::kMessage:
    case LogKind::kCount:
      out << e.text;
      break;
  }
  out << "\n";
  return out.str();
}

}  // namespace talos::rio
