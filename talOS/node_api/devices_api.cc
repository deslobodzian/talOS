// Device C ABI entry points split from node_api.cc so node_api.cc stays
// under the file-size cap while retaining all struct layout static_asserts.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>

#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/tuning.h"
#include "talOS/hardware/messages.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node_api/internal.h"
#include "talOS/node_api/node_api.h"

namespace {

using namespace talos::node_api;
using talos::HardwareLink;
using talos::detail::HardwareAccess;
using talos::detail::NodeAccess;

HardwareLink& EnsureLink(TalosNode* node) {
  return AsNode(node).extension<HardwareLink>();
}

HardwareLink& FindLink(TalosNode* node, std::size_t index) {
  auto* link = static_cast<HardwareLink*>(
      NodeAccess::find_extension(AsNode(node), typeid(HardwareLink)));
  if (link == nullptr) {
    throw std::out_of_range("no device handle at index " +
                            std::to_string(index));
  }
  return *link;
}

talos::detail::DeviceKind DeviceKindOf(std::int32_t kind) {
  if (kind < TALOS_DEVICE_MOTOR || kind > TALOS_DEVICE_CANDLE) {
    throw std::invalid_argument("unknown device kind " + std::to_string(kind));
  }
  return static_cast<talos::detail::DeviceKind>(kind);
}

talos::hardware::Mode MotorMode(std::int32_t mode) {
  if (mode < TALOS_MODE_NEUTRAL ||
      mode > TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT) {
    throw std::invalid_argument("unknown motor mode " + std::to_string(mode));
  }
  return static_cast<talos::hardware::Mode>(mode);
}

talos::hardware::LedMode LedModeOf(std::int32_t mode) {
  if (mode < TALOS_LED_MODE_OFF || mode > TALOS_LED_MODE_COLOR_FLOW) {
    throw std::invalid_argument("unknown LED mode " + std::to_string(mode));
  }
  return static_cast<talos::hardware::LedMode>(mode);
}

std::uint16_t Uint16Arg(std::int32_t value, const char* what) {
  if (value < 0 || value > std::numeric_limits<std::uint16_t>::max()) {
    throw std::invalid_argument(std::string{what} +
                                " out of range: " + std::to_string(value));
  }
  return static_cast<std::uint16_t>(value);
}

TalosSample* Out(TalosSample* out) {
  if (out == nullptr) throw std::invalid_argument("null TalosSample");
  *out = TalosSample{};
  return out;
}

struct TunableDoubleStore {
  explicit TunableDoubleStore(talos::Node& /*node*/) {}
  std::vector<talos::TunableDouble> params;
};

const talos::TunableDouble& FindTunable(const TalosNode* node,
                                        std::int64_t index) {
  auto* store = static_cast<const TunableDoubleStore*>(
      NodeAccess::find_extension(AsNode(node), typeid(TunableDoubleStore)));
  if (store == nullptr || index < 0 ||
      static_cast<std::size_t>(index) >= store->params.size()) {
    throw std::out_of_range("no tunable double at index " +
                            std::to_string(index));
  }
  return store->params[static_cast<std::size_t>(index)];
}

}  // namespace

extern "C" {

int64_t talos_device(TalosNode* node, int32_t kind, const char* name) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(HardwareAccess::add_device(
        EnsureLink(node), DeviceKindOf(kind), NonNull(name, "device name")));
  });
}

int32_t talos_robot_enabled(TalosNode* node) {
  return Guard<int32_t>(TALOS_ERR,
                        [&] { return talos::robot_enabled(AsNode(node)); });
}

int32_t talos_allow_untargeted_outputs(TalosNode* node) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    talos::AllowUntargetedOutputs(AsNode(node));
    return TALOS_OK;
  });
}

int32_t talos_hardware_sample_time(TalosNode* node, int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const std::optional<talos::Time> sampled = EnsureLink(node).sample_time();
    if (!sampled) return 0;
    *out_ns = sampled->nanos();
    return 1;
  });
}

int32_t talos_hardware_fresh(TalosNode* node, int64_t max_age_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const talos::HardwareLink& link = EnsureLink(node);
    return static_cast<int32_t>(max_age_ns < 0
                                    ? link.fresh()
                                    : link.fresh(talos::Duration{max_age_ns}));
  });
}

int32_t talos_hardware_age(TalosNode* node, int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const talos::Duration age = EnsureLink(node).age();
    if (age == talos::Duration::max()) return 0;
    *out_ns = age.count();
    return 1;
  });
}

int32_t talos_hardware_output_interruptions(TalosNode* node, uint64_t* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null out");
    *out = EnsureLink(node).output_interruptions();
    return TALOS_OK;
  });
}

int32_t talos_motor_set(TalosNode* node, int64_t index, int32_t mode,
                        double demand, double ff_volts, int32_t slot) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::motor_set(FindLink(node, idx), idx, MotorMode(mode), demand,
                              ff_volts, slot);
    return TALOS_OK;
  });
}

int32_t talos_motor_rezero(TalosNode* node, int64_t index,
                           double position_rot) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::motor_rezero(FindLink(node, idx), idx, position_rot);
    return TALOS_OK;
  });
}

int32_t talos_gyro_rezero(TalosNode* node, int64_t index, double yaw_rot) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::gyro_rezero(FindLink(node, idx), idx, yaw_rot);
    return TALOS_OK;
  });
}

int32_t talos_motor_zeroed(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    return static_cast<int32_t>(
        HardwareAccess::motor_zeroed(FindLink(node, idx), idx));
  });
}

int32_t talos_gyro_zeroed(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    return static_cast<int32_t>(
        HardwareAccess::gyro_zeroed(FindLink(node, idx), idx));
  });
}

int32_t talos_motor_clamped_count(TalosNode* node, int64_t index,
                                  uint64_t* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null out");
    const std::size_t idx = Index(index);
    *out = HardwareAccess::motor_clamped_count(FindLink(node, idx), idx);
    return TALOS_OK;
  });
}

int32_t talos_motor_hardware_index(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    return static_cast<int32_t>(
        HardwareAccess::motor_hardware_index(FindLink(node, idx), idx));
  });
}

int32_t talos_digital_output_set(TalosNode* node, int64_t index,
                                 int32_t value) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::digital_output_set(FindLink(node, idx), idx, value != 0);
    return TALOS_OK;
  });
}

int32_t talos_pwm_set(TalosNode* node, int64_t index, double output) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::pwm_set(FindLink(node, idx), idx, output);
    return TALOS_OK;
  });
}

int32_t talos_pwm_stop(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::pwm_stop(FindLink(node, idx), idx);
    return TALOS_OK;
  });
}

int32_t talos_candle_valid(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    return HardwareAccess::led_sample(FindLink(node, idx), idx).valid ? 1 : 0;
  });
}

int32_t talos_candle_set_off(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    HardwareAccess::led_off(FindLink(node, idx), idx);
    return TALOS_OK;
  });
}

int32_t talos_candle_set_solid(TalosNode* node, int64_t index, uint8_t r,
                               uint8_t g, uint8_t b, uint8_t w,
                               int32_t start_index, int32_t count,
                               uint8_t brightness) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    const std::uint16_t start = Uint16Arg(start_index, "start_index");
    const std::uint16_t cnt = Uint16Arg(count, "count");
    HardwareAccess::led_set(FindLink(node, idx), idx,
                            talos::hardware::LedRequest{
                                .mode = talos::hardware::LedMode::kSolid,
                                .r = r,
                                .g = g,
                                .b = b,
                                .w = w,
                                .start_index = start,
                                .count = cnt,
                                .rate_hz = 0.0f,
                                .brightness = brightness,
                            });
    return TALOS_OK;
  });
}

int32_t talos_candle_set_animation(TalosNode* node, int64_t index, int32_t mode,
                                   uint8_t r, uint8_t g, uint8_t b, uint8_t w,
                                   float rate_hz, int32_t start_index,
                                   int32_t count, uint8_t brightness) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const std::size_t idx = Index(index);
    const std::uint16_t start = Uint16Arg(start_index, "start_index");
    const std::uint16_t cnt = Uint16Arg(count, "count");
    HardwareAccess::led_set(FindLink(node, idx), idx,
                            talos::hardware::LedRequest{
                                .mode = LedModeOf(mode),
                                .r = r,
                                .g = g,
                                .b = b,
                                .w = w,
                                .start_index = start,
                                .count = cnt,
                                .rate_hz = rate_hz,
                                .brightness = brightness,
                            });
    return TALOS_OK;
  });
}

int32_t talos_motor_sample(TalosNode* node, int64_t index, TalosSample* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TalosSample& o = *Out(out);
    const std::size_t idx = Index(index);
    const auto s = HardwareAccess::motor_sample(FindLink(node, idx), idx);
    o.valid = s.valid;
    o.position = s.position_rot;
    o.velocity = s.velocity_rps;
    o.voltage = s.voltage;
    o.current = s.stator_current_a;
    o.temperature_c = s.temperature_c;
    o.supply_current_a = s.supply_current_a;
    o.forward_limit = HardwareAccess::motor_hard_limit(s, /*forward=*/true);
    o.reverse_limit = HardwareAccess::motor_hard_limit(s, /*forward=*/false);
    return TALOS_OK;
  });
}

int32_t talos_sensor_sample(TalosNode* node, int64_t index, TalosSample* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TalosSample& o = *Out(out);
    const std::size_t idx = Index(index);
    const auto s = HardwareAccess::sensor_sample(FindLink(node, idx), idx);
    o.valid = s.valid;
    o.position = s.position_rot;
    o.velocity = s.velocity_rps;
    o.pitch_rot = s.pitch_rot;
    o.roll_rot = s.roll_rot;
    o.detected = s.detected ? 1 : 0;
    return TALOS_OK;
  });
}

int32_t talos_motor_time(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const std::size_t idx = Index(index);
    const auto time =
        HardwareAccess::motor_time(FindLink(node, idx), idx, velocity != 0);
    if (!time) return 0;
    *out_ns = time->nanos();
    return 1;
  });
}

int32_t talos_sensor_time(TalosNode* node, int64_t index, int32_t velocity,
                          int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const std::size_t idx = Index(index);
    const auto time =
        HardwareAccess::sensor_time(FindLink(node, idx), idx, velocity != 0);
    if (!time) return 0;
    *out_ns = time->nanos();
    return 1;
  });
}

int32_t talos_motor_age(TalosNode* node, int64_t index, int32_t velocity,
                        int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const std::size_t idx = Index(index);
    const auto age =
        HardwareAccess::motor_age(FindLink(node, idx), idx, velocity != 0);
    if (!age) return 0;
    *out_ns = age->count();
    return 1;
  });
}

int32_t talos_sensor_age(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_ns == nullptr) throw std::invalid_argument("null out_ns");
    const std::size_t idx = Index(index);
    const auto age =
        HardwareAccess::sensor_age(FindLink(node, idx), idx, velocity != 0);
    if (!age) return 0;
    *out_ns = age->count();
    return 1;
  });
}

int32_t talos_digital_input_sample(TalosNode* node, int64_t index,
                                   TalosSample* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TalosSample& o = *Out(out);
    const std::size_t idx = Index(index);
    const auto s =
        HardwareAccess::digital_input_sample(FindLink(node, idx), idx);
    o.valid = s.valid;
    o.value = s.value;
    return TALOS_OK;
  });
}

int32_t talos_analog_input_sample(TalosNode* node, int64_t index,
                                  TalosSample* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TalosSample& o = *Out(out);
    const std::size_t idx = Index(index);
    const auto s =
        HardwareAccess::analog_input_sample(FindLink(node, idx), idx);
    o.valid = s.valid;
    o.voltage = s.voltage;
    return TALOS_OK;
  });
}

int32_t talos_encoder_sample(TalosNode* node, int64_t index, TalosSample* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TalosSample& o = *Out(out);
    const std::size_t idx = Index(index);
    const auto s = HardwareAccess::encoder_sample(FindLink(node, idx), idx);
    o.valid = s.valid;
    o.position = s.position_rot;
    o.velocity = s.velocity_rps;
    return TALOS_OK;
  });
}

int64_t talos_tunable_double_open(TalosNode* node, const char* key,
                                  int32_t has_fallback, double fallback,
                                  double min_value, double max_value) {
  return Guard<int64_t>(-1, [&] {
    talos::Node& n = AsNode(node);
    const char* name = NonNull(key, "key");
    talos::TunableDouble param =
        has_fallback != 0
            ? talos::TunableDouble(n, name, fallback, min_value, max_value)
            : talos::TunableDouble(n, name, min_value, max_value);
    auto& store = n.extension<TunableDoubleStore>();
    store.params.push_back(param);
    return static_cast<int64_t>(store.params.size() - 1);
  });
}

int32_t talos_tunable_double_get(const TalosNode* node, int64_t index,
                                 double* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null out");
    *out = FindTunable(node, index).value();
    return TALOS_OK;
  });
}

int32_t talos_tunable_double_saved(const TalosNode* node, int64_t index,
                                   double* out) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out == nullptr) throw std::invalid_argument("null out");
    *out = FindTunable(node, index).saved_value();
    return TALOS_OK;
  });
}

}  // extern "C"
