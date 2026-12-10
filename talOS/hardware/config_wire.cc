#include "config_wire.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace talos::hardware {
namespace {

template <typename WriterType>
void WriteConfig(WriterType& w, const Config& c) {
  w.Int(c.period_us, 4);
  w.Int(c.command_timeout_us, 4);
  w.Real(c.status_hz);
  w.Int(c.commissioned ? 1 : 0, 1);

  w.Int(c.motors.size(), 2);
  for (const auto& m : c.motors) {
    w.Int(m.id, 2);
    w.Text(m.name);
    w.Int(m.can_id, 4);
    w.Text(m.bus);
    w.Int(m.inverted ? 1 : 0, 1);
    w.Int(m.brake ? 1 : 0, 1);
    w.Int(m.master_id, 2);
    w.Int(m.oppose_master ? 1 : 0, 1);
    w.Real(m.supply_limit_a);
    w.Real(m.stator_limit_a);
    w.Real(m.max_voltage);
    w.Int(static_cast<uint8_t>(m.feedback), 1);
    w.Int(m.feedback_sensor_id, 2);
    w.Real(m.rotor_to_sensor_ratio);
    w.Real(m.sensor_to_mechanism_ratio);
    w.Int(m.continuous_wrap ? 1 : 0, 1);
    w.Int(m.soft_limits ? 1 : 0, 1);
    w.Real(m.reverse_limit_rot);
    w.Real(m.forward_limit_rot);
    w.Int(static_cast<uint8_t>(m.forward_limit_switch), 1);
    w.Int(static_cast<uint8_t>(m.reverse_limit_switch), 1);
    w.Real(m.max_velocity_rps);
    w.Real(m.cruise_velocity_rps);
    w.Real(m.acceleration_rps2);
    w.Real(m.jerk_rps3);
    w.Real(m.motion_magic_expo_kv);
    w.Real(m.motion_magic_expo_ka);
    for (const auto& g : m.slots) {
      for (double val : {g.p, g.i, g.d, g.s, g.v, g.a, g.g}) w.Real(val);
      w.Int(static_cast<uint8_t>(g.gravity_type), 1);
    }
    w.Int(static_cast<uint8_t>(m.controller), 1);
    w.Int(static_cast<uint8_t>(m.motor_arrangement), 1);
    w.Int(m.foc ? 1 : 0, 1);
    w.Real(m.max_torque_current_a);
  }

  w.Int(c.sensors.size(), 2);
  for (const auto& s : c.sensors) {
    w.Int(s.id, 2);
    w.Text(s.name);
    w.Int(static_cast<uint8_t>(s.kind), 1);
    w.Int(s.can_id, 4);
    w.Text(s.bus);
    w.Int(s.inverted ? 1 : 0, 1);
    for (double val :
         {s.offset_rot, s.mount_pitch_rot, s.mount_roll_rot,
          s.proximity_threshold_m, s.proximity_hysteresis_m,
          s.min_signal_strength, s.fov_center_x_deg, s.fov_center_y_deg,
          s.fov_range_x_deg, s.fov_range_y_deg}) {
      w.Real(val);
    }
  }

  w.Int(c.digital_inputs.size(), 2);
  for (const auto& di : c.digital_inputs) {
    w.Int(di.id, 2);
    w.Text(di.name);
    w.Int(di.dio, 4);
  }

  w.Int(c.digital_outputs.size(), 2);
  for (const auto& do_dev : c.digital_outputs) {
    w.Int(do_dev.id, 2);
    w.Text(do_dev.name);
    w.Int(do_dev.dio, 4);
  }

  w.Int(c.analog_inputs.size(), 2);
  for (const auto& ai : c.analog_inputs) {
    w.Int(ai.id, 2);
    w.Text(ai.name);
    w.Int(ai.channel, 4);
  }

  w.Int(c.encoders.size(), 2);
  for (const auto& enc : c.encoders) {
    w.Int(enc.id, 2);
    w.Text(enc.name);
    w.Int(static_cast<uint8_t>(enc.kind), 1);
    w.Int(enc.dio_a, 4);
    w.Int(enc.dio_b, 4);
    w.Real(enc.counts_per_rev);
    w.Real(enc.offset_rot);
  }

  w.Int(c.pwm_outputs.size(), 2);
  for (const auto& pwm : c.pwm_outputs) {
    w.Int(pwm.id, 2);
    w.Text(pwm.name);
    w.Int(pwm.channel, 4);
  }

  w.Int(c.leds.size(), 2);
  for (const auto& l : c.leds) {
    w.Int(l.id, 2);
    w.Text(l.name);
    w.Int(l.can_id, 4);
    w.Text(l.bus);
    w.Int(static_cast<uint8_t>(l.strip_type), 1);
    w.Real(l.brightness);
    w.Int(l.led_count, 2);
  }
}

void WriteReason(std::span<char> reason, const char* msg) noexcept {
  if (!reason.empty()) {
    std::snprintf(reason.data(), reason.size(), "%s", msg);
  }
}

}  // namespace

uint32_t ComputeCrc32(std::span<const uint8_t> bytes) {
  static const auto table = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k) {
        c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
      }
      t[i] = c;
    }
    return t;
  }();

  uint32_t crc = 0xFFFFFFFFu;
  for (uint8_t b : bytes) {
    crc = table[(crc ^ b) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

std::size_t SerializeConfigInto(const Config& c,
                                std::span<uint8_t> out) noexcept {
  detail::SpanByteWriter w{{out}};
  WriteConfig(w, c);
  return w.ok ? w.pos : 0;
}

std::vector<uint8_t> SerializeConfig(const Config& c) {
  std::vector<uint8_t> buf;
  detail::ByteWriter w{buf};
  WriteConfig(w, c);
  return buf;
}

bool DeserializeConfig(std::span<const uint8_t> bytes, Config& out) noexcept {
  Config c{};
  detail::ByteReader r{{bytes}};
  c.period_us = r.Int(4);
  c.command_timeout_us = r.Int(4);
  c.status_hz = r.Real();
  c.commissioned = (r.Int(1) == 1);

  const auto motor_count = r.Int(2);
  if (motor_count > kMaxMotors) return false;
  c.motors.resize(motor_count);
  for (std::size_t i = 0; i < motor_count; ++i) {
    auto& m = c.motors[i];
    m.id = r.Int(2);
    m.name = r.Text();
    m.can_id = r.Int32();
    m.bus = r.Text();
    m.inverted = (r.Int(1) == 1);
    m.brake = (r.Int(1) == 1);
    m.master_id = r.Int(2);
    const auto oppose_master = r.Int(1);
    if (oppose_master > 1) return false;
    m.oppose_master = oppose_master != 0;
    m.supply_limit_a = r.Real();
    m.stator_limit_a = r.Real();
    m.max_voltage = r.Real();
    const auto feedback = r.Int(1);
    if (feedback > static_cast<uint8_t>(Feedback::kSyncCANcoder)) {
      return false;
    }
    m.feedback = static_cast<Feedback>(feedback);
    m.feedback_sensor_id = r.Int(2);
    m.rotor_to_sensor_ratio = r.Real();
    m.sensor_to_mechanism_ratio = r.Real();
    m.continuous_wrap = (r.Int(1) == 1);
    m.soft_limits = (r.Int(1) == 1);
    m.reverse_limit_rot = r.Real();
    m.forward_limit_rot = r.Real();
    const auto forward_switch = r.Int(1);
    const auto reverse_switch = r.Int(1);
    if (forward_switch > static_cast<uint8_t>(LimitSwitch::kDisabled) ||
        reverse_switch > static_cast<uint8_t>(LimitSwitch::kDisabled)) {
      return false;
    }
    m.forward_limit_switch = static_cast<LimitSwitch>(forward_switch);
    m.reverse_limit_switch = static_cast<LimitSwitch>(reverse_switch);
    m.max_velocity_rps = r.Real();
    m.cruise_velocity_rps = r.Real();
    m.acceleration_rps2 = r.Real();
    m.jerk_rps3 = r.Real();
    m.motion_magic_expo_kv = r.Real();
    m.motion_magic_expo_ka = r.Real();
    for (auto& g : m.slots) {
      g.p = r.Real();
      g.i = r.Real();
      g.d = r.Real();
      g.s = r.Real();
      g.v = r.Real();
      g.a = r.Real();
      g.g = r.Real();
      const auto gravity_type = r.Int(1);
      if (gravity_type > static_cast<uint8_t>(GravityType::kArmCosine)) {
        return false;
      }
      g.gravity_type = static_cast<GravityType>(gravity_type);
    }
    const auto controller = r.Int(1);
    const auto arrangement = r.Int(1);
    if (controller > static_cast<uint8_t>(ControllerKind::kTalonFXS) ||
        arrangement > static_cast<uint8_t>(MotorArrangement::kVortexJst)) {
      return false;
    }
    m.controller = static_cast<ControllerKind>(controller);
    m.motor_arrangement = static_cast<MotorArrangement>(arrangement);
    const auto foc = r.Int(1);
    if (foc > 1) return false;
    m.foc = foc != 0;
    m.max_torque_current_a = r.Real();
  }

  const auto sensor_count = r.Int(2);
  if (sensor_count > kMaxSensors) return false;
  c.sensors.resize(sensor_count);
  for (std::size_t i = 0; i < sensor_count; ++i) {
    auto& s = c.sensors[i];
    s.id = r.Int(2);
    s.name = r.Text();
    const auto kind = r.Int(1);
    if (kind != static_cast<uint8_t>(SensorKind::kCANcoder) &&
        kind != static_cast<uint8_t>(SensorKind::kPigeon2) &&
        kind != static_cast<uint8_t>(SensorKind::kCANrange)) {
      return false;
    }
    s.kind = static_cast<SensorKind>(kind);
    s.can_id = r.Int32();
    s.bus = r.Text();
    s.inverted = (r.Int(1) == 1);
    for (double* dst :
         {&s.offset_rot, &s.mount_pitch_rot, &s.mount_roll_rot,
          &s.proximity_threshold_m, &s.proximity_hysteresis_m,
          &s.min_signal_strength, &s.fov_center_x_deg, &s.fov_center_y_deg,
          &s.fov_range_x_deg, &s.fov_range_y_deg}) {
      *dst = r.Real();
    }
  }

  const auto di_count = r.Int(2);
  if (di_count > kMaxDigitalInputs) return false;
  c.digital_inputs.resize(di_count);
  for (std::size_t i = 0; i < di_count; ++i) {
    c.digital_inputs[i].id = r.Int(2);
    c.digital_inputs[i].name = r.Text();
    c.digital_inputs[i].dio = r.Int32();
  }

  const auto do_count = r.Int(2);
  if (do_count > kMaxDigitalOutputs) return false;
  c.digital_outputs.resize(do_count);
  for (std::size_t i = 0; i < do_count; ++i) {
    c.digital_outputs[i].id = r.Int(2);
    c.digital_outputs[i].name = r.Text();
    c.digital_outputs[i].dio = r.Int32();
  }

  const auto ai_count = r.Int(2);
  if (ai_count > kMaxAnalogInputs) return false;
  c.analog_inputs.resize(ai_count);
  for (std::size_t i = 0; i < ai_count; ++i) {
    c.analog_inputs[i].id = r.Int(2);
    c.analog_inputs[i].name = r.Text();
    c.analog_inputs[i].channel = r.Int32();
  }

  const auto enc_count = r.Int(2);
  if (enc_count > kMaxEncoders) return false;
  c.encoders.resize(enc_count);
  for (std::size_t i = 0; i < enc_count; ++i) {
    c.encoders[i].id = r.Int(2);
    c.encoders[i].name = r.Text();
    const auto kind = r.Int(1);
    if (kind != static_cast<uint8_t>(EncoderKind::kQuadrature) &&
        kind != static_cast<uint8_t>(EncoderKind::kDutyCycle)) {
      return false;
    }
    c.encoders[i].kind = static_cast<EncoderKind>(kind);
    c.encoders[i].dio_a = r.Int32();
    c.encoders[i].dio_b = r.Int32();
    c.encoders[i].counts_per_rev = r.Real();
    c.encoders[i].offset_rot = r.Real();
  }

  const auto pwm_count = r.Int(2);
  if (pwm_count > kMaxPwmOutputs) return false;
  c.pwm_outputs.resize(pwm_count);
  for (std::size_t i = 0; i < pwm_count; ++i) {
    c.pwm_outputs[i].id = r.Int(2);
    c.pwm_outputs[i].name = r.Text();
    c.pwm_outputs[i].channel = r.Int32();
  }

  const auto led_count = r.Int(2);
  if (led_count > kMaxLeds) return false;
  c.leds.resize(led_count);
  for (std::size_t i = 0; i < led_count; ++i) {
    auto& l = c.leds[i];
    l.id = r.Int(2);
    l.name = r.Text();
    l.can_id = r.Int32();
    l.bus = r.Text();
    const auto strip = r.Int(1);
    if (strip > static_cast<uint8_t>(LedStripType::kBrgw)) return false;
    l.strip_type = static_cast<LedStripType>(strip);
    l.brightness = r.Real();
    l.led_count = static_cast<uint16_t>(r.Int(2));
  }

  if (!r.Done()) return false;
  out = c;
  return true;
}

void EncodeConfigChunkHeader(const ConfigChunkHeader& header, uint8_t* out) {
  if (out == nullptr) return;
  detail::PutLittleEndian(out + 0, header.config_id, 8);
  detail::PutLittleEndian(out + 8, header.total_crc32, 4);
  detail::PutLittleEndian(out + 12, header.total_bytes, 4);
  detail::PutLittleEndian(out + 16, header.chunk_index, 2);
  detail::PutLittleEndian(out + 18, header.chunk_count, 2);
  detail::PutLittleEndian(out + 20, header.chunk_bytes, 4);
}

ConfigChunkHeader DecodeConfigChunkHeader(const uint8_t* in) {
  ConfigChunkHeader header;
  if (in == nullptr) return header;
  header.config_id = detail::GetLittleEndian(in + 0, 8);
  header.total_crc32 =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 8, 4));
  header.total_bytes =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 12, 4));
  header.chunk_index =
      static_cast<uint16_t>(detail::GetLittleEndian(in + 16, 2));
  header.chunk_count =
      static_cast<uint16_t>(detail::GetLittleEndian(in + 18, 2));
  header.chunk_bytes =
      static_cast<uint32_t>(detail::GetLittleEndian(in + 20, 4));
  return header;
}

bool ConfigAssembler::BeginChunk(std::span<const uint8_t> payload,
                                 std::span<char> error_reason,
                                 ConfigChunkHeader& hdr_out,
                                 std::size_t& offset_out) noexcept {
  if (!error_reason.empty()) error_reason[0] = '\0';
  if (payload.size() < sizeof(ConfigChunkHeader)) {
    last_config_id_ = 0;
    WriteReason(error_reason, "chunk payload smaller than header");
    return false;
  }

  const ConfigChunkHeader hdr = DecodeConfigChunkHeader(payload.data());
  last_config_id_ = hdr.config_id;

  if (hdr.chunk_bytes == 0 || hdr.chunk_bytes > kMaxConfigChunkData ||
      payload.size() != sizeof(ConfigChunkHeader) + hdr.chunk_bytes) {
    WriteReason(error_reason, "chunk byte count mismatch");
    return false;
  }

  if (hdr.total_bytes == 0 || hdr.total_bytes > kMaxSerializedConfigSize ||
      hdr.chunk_count == 0 || hdr.chunk_count > kMaxConfigChunkCount ||
      hdr.chunk_count > hdr.total_bytes || hdr.chunk_index >= hdr.chunk_count) {
    WriteReason(error_reason, "invalid chunk index or count");
    return false;
  }

  // Every non-final chunk has the same stride. Infer it from a final chunk
  // too, so out-of-order delivery gets the same bounds checks.
  const bool final_chunk = hdr.chunk_index == hdr.chunk_count - 1;
  std::size_t stride = hdr.chunk_bytes;
  if (final_chunk && hdr.chunk_count > 1) {
    if (hdr.chunk_bytes >= hdr.total_bytes ||
        (hdr.total_bytes - hdr.chunk_bytes) % (hdr.chunk_count - 1) != 0) {
      WriteReason(error_reason, "invalid final chunk size");
      return false;
    }
    stride = (hdr.total_bytes - hdr.chunk_bytes) / (hdr.chunk_count - 1);
  }
  const std::size_t offset = std::size_t{hdr.chunk_index} * stride;
  if (stride == 0 || stride > kMaxConfigChunkData ||
      hdr.chunk_count != (hdr.total_bytes + stride - 1) / stride ||
      offset >= hdr.total_bytes ||
      hdr.chunk_bytes !=
          std::min(stride, std::size_t{hdr.total_bytes} - offset)) {
    WriteReason(error_reason, "chunk data exceeds transfer bounds");
    return false;
  }

  if (chunk_count_ == 0 || active_config_id_ != hdr.config_id) {
    active_config_id_ = hdr.config_id;
    total_crc32_ = hdr.total_crc32;
    total_bytes_ = hdr.total_bytes;
    chunk_count_ = hdr.chunk_count;
    chunk_stride_ = stride;
    received_chunks_.reset();
    std::fill_n(assembled_buffer_.data(), total_bytes_, uint8_t{0});
    received_count_ = 0;
  } else if (hdr.total_bytes != total_bytes_ ||
             hdr.total_crc32 != total_crc32_ ||
             hdr.chunk_count != chunk_count_ || stride != chunk_stride_) {
    WriteReason(error_reason, "inconsistent chunk metadata");
    ResetAssembly();
    return false;
  }

  hdr_out = hdr;
  offset_out = offset;
  return true;
}

ConfigAssembler::Status ConfigAssembler::FinalizeIfComplete(
    std::span<char> error_reason) noexcept {
  if (received_count_ < chunk_count_) {
    return Status::kIncomplete;
  }

  const std::span<const uint8_t> assembled{assembled_buffer_.data(),
                                           total_bytes_};
  const uint32_t actual_crc = ComputeCrc32(assembled);
  if (actual_crc != total_crc32_) {
    if (!error_reason.empty()) {
      std::snprintf(error_reason.data(), error_reason.size(),
                    "assembled CRC mismatch (expected %u, got %u)",
                    total_crc32_, actual_crc);
    }
    ResetAssembly();
    return Status::kCrcMismatch;
  }

  Config parsed;
  if (!DeserializeConfig(assembled, parsed)) {
    WriteReason(error_reason, "failed to deserialize config bytes");
    ResetAssembly();
    return Status::kMalformedConfig;
  }

  const uint64_t actual_id = TryConfigurationId(parsed);
  if (actual_id == 0 || actual_id != active_config_id_) {
    WriteReason(error_reason, actual_id == 0 ? "config failed validation"
                                             : "config id mismatch");
    ResetAssembly();
    return Status::kMalformedConfig;
  }

  if (!CheckCeilingsInto(parsed, error_reason)) {
    ResetAssembly();
    return Status::kCeilingExceeded;
  }

  config_ = parsed;
  ResetAssembly();
  return Status::kComplete;
}

ConfigAssembler::Status ConfigAssembler::AddChunk(
    std::span<const uint8_t> payload, std::string& error_reason) noexcept try {
  std::array<char, 160> buf{};
  const Status status = AddChunk(payload, std::span<char>{buf});
  if (buf[0] != '\0') error_reason = buf.data();
  return status;
} catch (...) {
  // Allocation failures in error reporting must not escape the gateway's
  // safety loop.
  Reset();
  error_reason.clear();
  return Status::kInvalidChunk;
}

void ConfigAssembler::Reset() noexcept {
  ResetAssembly();
  last_config_id_ = 0;
}

void ConfigAssembler::ResetAssembly() noexcept {
  active_config_id_ = 0;
  total_crc32_ = 0;
  total_bytes_ = 0;
  chunk_count_ = 0;
  received_count_ = 0;
  chunk_stride_ = 0;
  received_chunks_.reset();
}

std::vector<uint8_t> PersistedConfig(const Config& config) {
  const auto body = SerializeConfig(config);
  std::vector<uint8_t> bytes;
  bytes.reserve(kPersistedConfigHeaderBytes + body.size() + 4);
  bytes.assign(kPersistedConfigMagic.begin(), kPersistedConfigMagic.end());
  detail::ByteWriter writer{bytes};
  writer.Int(protocol::kProtocolVersion, 2);
  bytes.insert(bytes.end(), body.begin(), body.end());
  writer.Int(ComputeCrc32(bytes), 4);
  return bytes;
}

bool LoadPersistedConfig(std::span<const uint8_t> bytes, Config& config) {
  if (bytes.size() < kPersistedConfigHeaderBytes + 4 ||
      bytes.size() > kMaxPersistedConfigSize) {
    return false;
  }
  if (!std::equal(kPersistedConfigMagic.begin(), kPersistedConfigMagic.end(),
                  bytes.begin())) {
    return false;
  }
  detail::ByteReader version{{bytes.subspan(kPersistedConfigMagic.size(), 2)}};
  if (version.Int(2) != protocol::kProtocolVersion) return false;
  const auto covered = bytes.first(bytes.size() - 4);
  detail::ByteReader trailer{{bytes.last(4)}};
  if (ComputeCrc32(covered) != trailer.Int(4)) return false;
  Config parsed;
  if (!DeserializeConfig(covered.subspan(kPersistedConfigHeaderBytes),
                         parsed) ||
      !CheckCeilingsInto(parsed, {}) || !IsValid(parsed)) {
    return false;
  }
  config = std::move(parsed);
  return true;
}

}  // namespace talos::hardware
