#include "talOS/devices/devices.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/devices_internal.h"
#include "talOS/hardware/boot_history.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"

namespace talos {
namespace {

static_assert(std::string_view{hardware::kRequestTopicPrefix} ==
                  introspect::naming::kRequestTopicPrefix,
              "hardware::kRequestTopicPrefix must match "
              "introspect::naming::kRequestTopicPrefix");

using detail::FindSample;
using detail::HardwareAccess;
using hardware::Packet;
using Kind = detail::DeviceKind;

bool IsOutput(Kind kind) {
  return kind == Kind::kMotor || kind == Kind::kDigitalOutput ||
         kind == Kind::kPwm || kind == Kind::kCANdle;
}

const char* KindLabel(Kind kind) {
  switch (kind) {
    case Kind::kMotor:
      return "motor";
    case Kind::kCANcoder:
      return "CANcoder";
    case Kind::kGyro:
      return "gyro (Pigeon2)";
    case Kind::kDigitalInput:
      return "digital input";
    case Kind::kDigitalOutput:
      return "digital output";
    case Kind::kAnalogInput:
      return "analog input";
    case Kind::kEncoder:
      return "encoder";
    case Kind::kPwm:
      return "PWM output";
    case Kind::kCANrange:
      return "CANrange";
    case Kind::kCANdle:
      return "CANdle";
  }
  return "device";
}

const char* KindTable(Kind kind) {
  switch (kind) {
    case Kind::kMotor:
      return "motors";
    case Kind::kCANcoder:
    case Kind::kGyro:
    case Kind::kCANrange:
      return "sensors";
    case Kind::kDigitalInput:
      return "digital_inputs";
    case Kind::kDigitalOutput:
      return "digital_outputs";
    case Kind::kAnalogInput:
      return "analog_inputs";
    case Kind::kEncoder:
      return "encoders";
    case Kind::kPwm:
      return "pwm_outputs";
    case Kind::kCANdle:
      return "leds";
  }
  return "devices";
}

Duration StatusPeriodsBound(double status_hz, double periods, bool ceil_round) {
  // INT64_MAX / 1000.0 = 9223372036854776.0 in IEEE-754 double, so strictly
  // less yields at most 9223372036854774.0, guaranteeing us * 1000 <=
  // INT64_MAX.
  constexpr double kMaxMicros =
      static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 1000.0;
  if (!std::isfinite(status_hz) || status_hz <= 0.0) {
    throw std::invalid_argument("status_hz must be finite and positive");
  }
  const double raw_us = periods * 1e6 / status_hz;
  const double rounded_us = ceil_round ? std::ceil(raw_us) : std::round(raw_us);
  if (!std::isfinite(rounded_us) || rounded_us >= kMaxMicros) {
    throw std::invalid_argument("status_hz is too small for age bound");
  }
  return std::chrono::microseconds{static_cast<std::int64_t>(rounded_us)};
}

}  // namespace

namespace detail {

void RequireConstruction(Node& node, std::string_view what) {
  try {
    node.after_update({});
  } catch (const std::invalid_argument&) {
    return;
  } catch (const std::logic_error&) {
    throw std::logic_error(std::string{node.name()} + ": " + std::string{what} +
                           " must be called in the constructor");
  }
}

}  // namespace detail

std::uint16_t HardwareAccess::device_id(const config::RobotConfig& config,
                                        std::string_view subsystem, Kind kind,
                                        std::string_view name) {
  const hardware::Devices* owned = config.GetDevices(std::string{subsystem});
  const hardware::Config& hw = config.hardware;
  std::string have;

  auto search = [&](const auto& configs, const std::vector<std::uint16_t>& ids,
                    auto accept) -> std::optional<std::uint16_t> {
    for (const std::uint16_t id : ids) {
      for (const auto& device : configs) {
        if (device.id != id || !accept(device)) continue;
        if (device.name == name) return id;
        have += have.empty() ? "" : ", ";
        have += device.name;
      }
    }
    return std::nullopt;
  };
  auto any = [](const auto&) { return true; };
  auto sensor_of = [](hardware::SensorKind sensor) {
    return
        [sensor](const hardware::SensorConfig& c) { return c.kind == sensor; };
  };

  std::optional<std::uint16_t> found;
  if (owned != nullptr) {
    switch (kind) {
      case Kind::kMotor:
        found = search(hw.motors, owned->motors, any);
        break;
      case Kind::kCANcoder:
        found = search(hw.sensors, owned->sensors,
                       sensor_of(hardware::SensorKind::kCANcoder));
        break;
      case Kind::kGyro:
        found = search(hw.sensors, owned->sensors,
                       sensor_of(hardware::SensorKind::kPigeon2));
        break;
      case Kind::kDigitalInput:
        found = search(hw.digital_inputs, owned->digital_inputs, any);
        break;
      case Kind::kDigitalOutput:
        found = search(hw.digital_outputs, owned->digital_outputs, any);
        break;
      case Kind::kAnalogInput:
        found = search(hw.analog_inputs, owned->analog_inputs, any);
        break;
      case Kind::kEncoder:
        found = search(hw.encoders, owned->encoders, any);
        break;
      case Kind::kPwm:
        found = search(hw.pwm_outputs, owned->pwm_outputs, any);
        break;
      case Kind::kCANrange:
        found = search(hw.sensors, owned->sensors,
                       sensor_of(hardware::SensorKind::kCANrange));
        break;
      case Kind::kCANdle:
        found = search(hw.leds, owned->leds, any);
        break;
    }
  }
  if (found) return *found;
  throw std::invalid_argument(
      std::string{subsystem} + ": no " + KindLabel(kind) + " named '" +
      std::string{name} + "' in [" + KindTable(kind) + "] of subsystem '" +
      std::string{subsystem} + "' (" +
      (have.empty() ? std::string{"it has none"} : "it has: " + have) + ")");
}

// Whether the pair of the last request sent and one built now counts
// (HardwareLink::output_interruptions). Within one boot the epoch only
// grows, and a retired boot's state is never latched again, so once true
// it stays true until the next request is sent.
bool HardwareLink::Impl::InterruptedSinceFlush() const {
  return flushed &&
         (state.boot_id != flushed_boot_id || state.epoch != flushed_epoch ||
          node.now() - flushed_at > owner_timeout);
}

std::uint64_t HardwareLink::Impl::Interruptions() const {
  return interruptions + (InterruptedSinceFlush() ? 1 : 0);
}

bool HardwareLink::Impl::Fresh() const {
  return have_state && node.now() - state_published < timeout;
}

Duration HardwareLink::Impl::Age() const {
  return have_state ? node.now() - state_published : Duration::max();
}

bool HardwareLink::Impl::Enabled() const {
  return Fresh() && hardware::GatewayReady(state);
}

std::optional<Time> HardwareLink::Impl::SampleTime() const {
  if (!Fresh() || !bridge_status.fresh(timeout)) return std::nullopt;
  const ::bridge::BridgeStatus& clock = bridge_status.value();
  if (!clock.clock_offset_valid() || clock.clock_boot_id() != state.boot_id) {
    return std::nullopt;
  }
  constexpr std::int64_t kMaxUs =
      std::numeric_limits<std::int64_t>::max() / 1000;
  constexpr std::int64_t kMinUs =
      std::numeric_limits<std::int64_t>::min() / 1000;
  const std::uint64_t sample_us = state.sample_time_us;
  const std::int64_t offset_us = clock.clock_offset_us();
  std::int64_t us = 0;
  if (offset_us >= 0) {
    const auto max_us = static_cast<std::uint64_t>(kMaxUs);
    const auto off = static_cast<std::uint64_t>(offset_us);
    if (sample_us > max_us || off > max_us - sample_us) return std::nullopt;
    us = static_cast<std::int64_t>(sample_us + off);
  } else {
    const std::uint64_t neg = static_cast<std::uint64_t>(-(offset_us + 1)) + 1;
    if (sample_us >= neg) {
      const std::uint64_t diff = sample_us - neg;
      if (diff > static_cast<std::uint64_t>(kMaxUs)) return std::nullopt;
      us = static_cast<std::int64_t>(diff);
    } else {
      const std::uint64_t mag = neg - sample_us;
      if (mag > static_cast<std::uint64_t>(-kMinUs)) return std::nullopt;
      us = -static_cast<std::int64_t>(mag);
    }
  }
  return Time::from_nanos(us * 1000);
}

HardwareLink::Impl::Device& HardwareLink::Impl::At(std::size_t index,
                                                   Kind kind) {
  if (index >= devices.size() || devices[index].kind != kind) {
    throw std::out_of_range(std::string{node.name()} + ": no " +
                            KindLabel(kind) + " handle at index " +
                            std::to_string(index));
  }
  return devices[index];
}

const HardwareLink::Impl::Device& HardwareLink::Impl::At(std::size_t index,
                                                         Kind kind) const {
  return const_cast<Impl*>(this)->At(index, kind);
}

// The device an output setter commands. Outputs are taken only on the
// loop thread, inside update(): Flush() runs after each update() and sends
// neutral for every output that update() did not set, so a command from
// the constructor, every() or a message callback would reach the hardware
// for at most one tick (from a timer slower than the tick, a pulse).
// Off the loop thread a setter throws naming its device, read under
// devices_growth: the kind and name, fixed once the device is added.
HardwareLink::Impl::Device& HardwareLink::Impl::Output(
    std::size_t index, Kind kind, std::string_view setter) {
  try {
    detail::NodeAccess::require_loop_thread(node, setter);
  } catch (const std::logic_error&) {
    throw std::logic_error(
        std::string{node.name()} + ": " + std::string{setter} + " on " +
        OffThreadLabel(index, kind) + " must run on the node's loop thread");
  }
  Device& device = At(index, kind);
  if (!detail::NodeAccess::in_update(node)) {
    throw std::logic_error(
        std::string{node.name()} + ": " + std::string{setter} + " on " +
        KindLabel(kind) + " '" + device.name +
        "' called outside update(); set outputs in update(), since the "
        "flush after each update() sends neutral for every output it did "
        "not set");
  }
  return device;
}

// Called off the loop thread. The lock covers only reads and a copy into
// capacity reserved before it was taken, never an allocation, so the loop
// thread in add_device never waits on this thread's allocator: the first
// pass reads the name's size, the reserve happens unlocked, and the
// second pass assigns within that capacity (a name never changes once
// added, so its size cannot have grown).
std::string HardwareLink::Impl::OffThreadLabel(std::size_t index,
                                               Kind kind) const {
  std::string name;
  bool found = false;
  for (;;) {
    std::size_t size = 0;
    {
      const std::lock_guard lock{devices_growth};
      found = index < devices.size() && devices[index].kind == kind;
      if (!found) break;
      size = devices[index].name.size();
      if (size <= name.capacity()) {
        name.assign(devices[index].name);
        break;
      }
    }
    name.reserve(size);
  }
  if (!found) {
    return std::string{KindLabel(kind)} + " handle " + std::to_string(index);
  }
  return std::string{KindLabel(kind)} + " '" + name + "'";
}

const HardwareLink::Impl::Device& HardwareLink::Impl::SensorAt(
    std::size_t index) const {
  if (index < devices.size() && (devices[index].kind == Kind::kGyro ||
                                 devices[index].kind == Kind::kCANcoder ||
                                 devices[index].kind == Kind::kCANrange)) {
    return devices[index];
  }
  throw std::out_of_range(std::string{node.name()} +
                          ": no sensor handle at index " +
                          std::to_string(index));
}

// Decoded, then latched only when AcceptState takes it: this config's id,
// not a recently retired gateway boot, and newer than the last sample from
// the same boot.
void HardwareLink::Impl::OnState(const void* data) {
  Packet packet{};
  std::memcpy(&packet, data, sizeof packet);
  hardware::State next{};
  if (!hardware::Decode(packet.bytes(), next)) return;
  if (!hardware::AcceptState(have_state, state, config_id, next,
                             boots.retired(next.boot_id))) {
    return;
  }
  if (!boots.current(next.boot_id)) boots.Enter(next.boot_id);
  if (have_state) ForgetZeros(next);
  MarkSpell(next);
  state = next;
  have_state = true;
  HoldPositions();
  state_published = node.now() - detail::NodeAccess::subscription_age(
                                     node, state_subscription);
  if (detail::NodeAccess::phase_lock_enabled(node)) {
    detail::NodeAccess::trigger_phase_lock_tick(node);
  }
}

// Where the enable spell `next` shows starts, as the earliest gateway-clock
// sample time a Driver Station packet may carry for a Target to select
// under it (spell_from_us). Runs on each accepted state, with `state` still
// the one before it. The gateway takes its enable and the Driver Station
// sampler its mode from the same flags in the same tick (except a tick
// with its socket closed, which runs disabled and sends nothing), stamps a
// packet with its tick's start and a State after that tick's read, and
// starts a new epoch on each enable and disable edge (except while a
// configuration is in progress, when its States show no enable and the
// commit starts one); each exception only refuses more. So a packet
// sampled before the disable that preceded this spell is sampled no later
// than:
//   - the first state, or the first of a new boot: that state's sample
//     time (nothing earlier of its boot was seen);
//   - an enable edge between consecutive states (sequence + 1): the
//     disabled state's sample time, while the enable tick's own packet is
//     sampled after it, so the spell starts 1 us later and a normal enable
//     adds no neutral tick;
//   - a sequence gap holding a new epoch or an enable edge: the new
//     state's sample time, since an edge may hide in the gap.
// A new epoch between consecutive enabled states (an apply failure, a
// command expiry, total loss) leaves room for no disabled tick, and moves
// nothing.
void HardwareLink::Impl::MarkSpell(const hardware::State& next) {
  if (!have_state || next.boot_id != state.boot_id) {
    spell_from_us = next.sample_time_us;
    return;
  }
  const bool consecutive = next.sequence == state.sequence + 1;
  const bool enable_edge = (next.flags & hardware::kEnabled) != 0 &&
                           (state.flags & hardware::kEnabled) == 0;
  if (consecutive && enable_edge) {
    spell_from_us = state.sample_time_us + 1;
  } else if (!consecutive && (enable_edge || next.epoch != state.epoch)) {
    spell_from_us = next.sample_time_us;
  }
}

// A software zero holds only in the hardware frame it was taken in, and a
// gateway boot change or a device reset may have restarted that frame.
// ForgetZeros runs on each accepted state, with `state` still the one
// before it:
//   - a boot id change drops every zero (a new boot may come with
//     power-cycled devices);
//   - a device_reset_count change with next.sequence == state.sequence + 1
//     (the gateway tick right after the one seen last) drops the zeros of
//     this node's devices that `next` masks: the gateway counts a reset
//     and masks the device, with its followers and remote-sensor
//     consumers, in the same State;
//   - any other device_reset_count change drops every zero: the masking
//     State may have been lost (a link outage, a bridge restart, dropped
//     datagrams, a tick with no socket) and the device restored since.
// A motor whose config sets position_frame = "absolute" keeps its zero:
// its remote CANcoder's frame survives a reset. A dropped zero keeps its
// offset, so dropping does not move position() or yaw(); it reads zeroed()
// false and holds the motor's position goals neutral until the node
// rezeroes.
void HardwareLink::Impl::ForgetZeros(const hardware::State& next) {
  const bool reboot = next.boot_id != state.boot_id;
  if (!reboot &&
      next.counters.device_reset_count == state.counters.device_reset_count) {
    return;
  }
  const bool consecutive = !reboot && next.sequence == state.sequence + 1;
  for (Device& device : devices) {
    if (!device.zeroed || AbsoluteFrame(device)) continue;
    if (consecutive && Valid(next, device)) continue;
    device.zeroed = false;
  }
}

// Records each position-reading device's position from the new state
// while its sample there is valid. A loop over this node's handles, with
// no allocation.
void HardwareLink::Impl::HoldPositions() {
  for (Device& device : devices) {
    switch (device.kind) {
      case Kind::kMotor:
        Hold(device, state.motors, state.motor_count);
        break;
      case Kind::kCANcoder:
      case Kind::kGyro:
        Hold(device, state.sensors, state.sensor_count);
        break;
      case Kind::kEncoder:
        Hold(device, state.encoders, state.encoder_count);
        break;
      default:
        break;
    }
  }
}

bool HardwareLink::Impl::AbsoluteFrame(const Device& device) {
  return device.motor_config != nullptr &&
         device.motor_config->absolute_position_frame.value;
}

bool HardwareLink::Impl::Valid(const hardware::State& in, Device& device) {
  switch (device.kind) {
    case Kind::kMotor:
      return FindSample(in.motors, in.motor_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kCANcoder:
    case Kind::kGyro:
    case Kind::kCANrange:
      return FindSample(in.sensors, in.sensor_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kEncoder:
      return FindSample(in.encoders, in.encoder_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kDigitalInput:
      return FindSample(in.digital_inputs, in.digital_input_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kDigitalOutput:
      return FindSample(in.digital_outputs, in.digital_output_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kAnalogInput:
      return FindSample(in.analog_inputs, in.analog_input_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kPwm:
      return FindSample(in.pwm_outputs, in.pwm_output_count, device.id,
                        device.sample_index)
          .valid;
    case Kind::kCANdle:
      return FindSample(in.leds, in.led_count, device.id, device.sample_index)
          .valid;
  }
  return false;
}

// Records that the running update() commanded `device`.
void HardwareLink::Impl::Commanded(Device& device) const {
  device.set_update = detail::NodeAccess::next_update(node);
}

// Whether update() `tick` set an output to something other than neutral: a
// motor mode other than neutral, a digital output true or a PWM output to
// a pulse (0, the centre pulse, included).
bool HardwareLink::Impl::SetNonNeutral(std::uint64_t tick) const {
  for (const Device& device : devices) {
    if (device.set_update != tick) continue;
    if ((device.kind == Kind::kMotor &&
         device.motor.mode != hardware::Mode::kNeutral) ||
        (device.kind == Kind::kDigitalOutput && device.digital) ||
        (device.kind == Kind::kPwm &&
         device.pwm.mode != hardware::PwmMode::kOff) ||
        (device.kind == Kind::kCANdle &&
         device.led.mode != hardware::LedMode::kOff)) {
      return true;
    }
  }
  return false;
}

// Live-target output gate: a tick drives only while robot_enabled and, unless
// the node called AllowUntargetedOutputs, a talos::Target of the node returned
// a target during the update() that just ran (NodeAccess::next_update reads
// that update()'s index here), and it sends only what that update() set.
// A tick that does not drive sends every output neutral and still sends
// the request.
void HardwareLink::Impl::Flush() {
  const std::uint64_t tick = detail::NodeAccess::next_update(node);
  const bool targeted = detail::NodeAccess::untargeted_outputs(node) ||
                        live_target_update == tick;
  const bool enabled = Enabled();
  if (have_state) {
    hardware::Command command = hardware::NeutralCommand(state, motor_ids);
    const bool drive = enabled && targeted;
    for (std::size_t i = 0; i < command.count; ++i) {
      const Device& motor = devices[motor_devices[i]];
      if (drive && motor.set_update == tick) command.motors[i] = motor.motor;
    }
    for (const Device& device : devices) {
      if (device.set_update != tick) continue;
      if (device.kind == Kind::kDigitalOutput &&
          command.digital_output_count < hardware::kMaxDigitalOutputs) {
        command.digital_outputs[command.digital_output_count++] = {
            device.id, drive && device.digital};
      } else if (device.kind == Kind::kPwm &&
                 command.pwm_output_count < hardware::kMaxPwmOutputs) {
        command.pwm_outputs[command.pwm_output_count++] =
            drive ? device.pwm : hardware::PwmRequest{.id = device.id};
      } else if (device.kind == Kind::kCANdle &&
                 command.led_count < hardware::kMaxLeds) {
        command.leds[command.led_count++] =
            drive ? device.led : hardware::LedRequest{.id = device.id};
      }
    }
    Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(hardware::Encode(command, packet.data));
    if (packet.size > 0) {
      detail::NodeAccess::publisher_send(node, request, &packet, sizeof packet);
      // This request closes the pair InterruptedSinceFlush judged, with
      // the same state and node.now() update() read it with.
      interruptions = Interruptions();
      flushed = true;
      flushed_boot_id = command.boot_id;
      flushed_epoch = command.epoch;
      flushed_at = node.now();
    }
  }
  // Outputs held back: enabled, not targeted, and update() set one
  // non-neutral. The node's registry row carries it while it lasts
  // (NodeAccess::set_outputs_held: a store only when it changes), and the
  // first tick of each enabled spell that holds also writes one line,
  // whole with one fwrite from the line built at registration: no
  // allocation on the tick.
  const bool held = enabled && !targeted && SetNonNeutral(tick);
  detail::NodeAccess::set_outputs_held(node, held);
  if (!enabled) {
    withheld_reported = false;
  } else if (held && !withheld_reported) {
    std::fwrite(withheld_line.data(), 1, withheld_line.size(), stderr);
    withheld_reported = true;
  }
}

HardwareLink::HardwareLink(Node& node) : impl_{std::make_unique<Impl>(node)} {
  Impl& impl = *impl_;
  // A copy of the config the node already parsed, not a second parse: the
  // commissioned bit below must not leak into the node's own view.
  impl.config = detail::NodeAccess::robot_config(node);
  // The bridge treats the config as commissioned under --sim, and the
  // commissioned bit is part of the config id both ends compare.
  if (node.simulation()) impl.config.hardware.commissioned = true;
  impl.config_id = hardware::ConfigurationId(impl.config.hardware);
  impl.timeout =
      std::chrono::microseconds{impl.config.hardware.command_timeout_us};
  // The bridge's rule for this subsystem, from the same period it takes.
  impl.owner_timeout = std::chrono::microseconds{hardware::OwnerTimeoutUs(
      static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(node.period())
              .count()),
      impl.config.hardware.command_timeout_us)};
  impl.state_subscription = detail::NodeAccess::add_subscription(
      node, hardware::kStateTopic, sizeof(Packet), alignof(Packet),
      schema::Of<Packet>(), /*optional=*/false,
      [&impl](const void* data) { impl.OnState(data); });
  impl.bridge_status =
      node.subscribe<::bridge::BridgeStatus>(::bridge::topics::kStatus);
}

HardwareLink::~HardwareLink() = default;

bool HardwareLink::enabled() const { return impl_->Enabled(); }

bool HardwareLink::fresh() const { return impl_->Fresh(); }

bool HardwareLink::fresh(Duration max_age) const {
  return impl_->have_state && impl_->Age() < max_age;
}

Duration HardwareLink::age() const { return impl_->Age(); }

std::optional<Time> HardwareLink::sample_time() const {
  return impl_->SampleTime();
}

std::uint64_t HardwareLink::output_interruptions() const {
  return impl_->Interruptions();
}

const config::RobotConfig& HardwareLink::config() const {
  return impl_->config;
}

void HardwareLink::EnablePhaseLock(Duration fallback_period) {
  detail::NodeAccess::require_loop_thread(impl_->node,
                                          "HardwareLink::EnablePhaseLock");
  detail::NodeAccess::enable_phase_lock(impl_->node, impl_->state_subscription,
                                        fallback_period);
}

void HardwareLink::EnablePhaseLock() {
  const Duration period = impl_->node.period();
  if (period > Duration::max() - kDefaultPhaseLockFallbackMargin) {
    throw std::invalid_argument(
        std::string{impl_->node.name()} +
        ": default phase-lock fallback period overflows Duration");
  }
  EnablePhaseLock(period + kDefaultPhaseLockFallbackMargin);
}

bool HardwareLink::phase_lock_enabled() const {
  return detail::NodeAccess::phase_lock_enabled(impl_->node);
}

Duration HardwareLink::phase_lock_fallback() const {
  return detail::NodeAccess::phase_lock_fallback(impl_->node);
}

bool robot_enabled(Node& node) {
  return node.extension<HardwareLink>().enabled();
}

void EnableHardwarePhaseLock(Node& node, Duration fallback_period) {
  node.extension<HardwareLink>().EnablePhaseLock(fallback_period);
}

void EnableHardwarePhaseLock(Node& node) {
  node.extension<HardwareLink>().EnablePhaseLock();
}

void AllowUntargetedOutputs(Node& node) {
  detail::NodeAccess::mark_untargeted_outputs(node);
}

void HardwareAccess::note_live_target(HardwareLink& link) {
  HardwareLink::Impl& impl = *link.impl_;
  impl.live_target_update = detail::NodeAccess::next_update(impl.node);
}

std::uint64_t HardwareAccess::boot_id(const HardwareLink& link) {
  const HardwareLink::Impl& impl = *link.impl_;
  return impl.have_state ? impl.state.boot_id : 0;
}

bool HardwareAccess::raw_enabled(const HardwareLink& link) {
  const HardwareLink::Impl& impl = *link.impl_;
  return impl.have_state && (impl.state.flags & hardware::kEnabled) != 0;
}

std::uint64_t HardwareAccess::spell_from_us(const HardwareLink& link) {
  return link.impl_->spell_from_us;
}

bool HardwareAccess::device_zeroed_for_test(const HardwareLink& link,
                                            std::size_t index) {
  return link.impl_->devices.at(index).zeroed;
}

void HardwareAccess::set_device_zeroed_for_test(HardwareLink& link,
                                                std::size_t index,
                                                bool zeroed) {
  link.impl_->devices.at(index).zeroed = zeroed;
}

void RequireInUpdate(const Node& node, std::string_view what) {
  detail::NodeAccess::require_loop_thread(node, what);
  if (!detail::NodeAccess::in_update(node)) {
    throw std::logic_error(std::string{node.name()} + ": " + std::string{what} +
                           " called outside update(); make requests in "
                           "update(), where they apply to this tick");
  }
}

Duration RezeroAgeBound(const hardware::Config& config) {
  constexpr double kStatusPeriods = 2;
  return StatusPeriodsBound(config.status_hz, kStatusPeriods,
                            /*ceil_round=*/false);
}

Duration ReadinessAgeBound(const hardware::Config& config) {
  // The RoboRIO's LATE threshold, rounded as it rounds it.
  constexpr double kStatusPeriods = 4;
  return StatusPeriodsBound(config.status_hz, kStatusPeriods,
                            /*ceil_round=*/true);
}

std::size_t HardwareAccess::add_device(HardwareLink& link, Kind kind,
                                       std::string_view name) {
  HardwareLink::Impl& impl = *link.impl_;
  detail::NodeAccess::require_loop_thread(impl.node, "device handle");
  const std::uint16_t id = device_id(impl.config, impl.node.name(), kind, name);
  for (std::size_t i = 0; i < impl.devices.size(); ++i) {
    if (impl.devices[i].id == id && impl.devices[i].kind == kind) return i;
  }
  detail::RequireConstruction(impl.node, "device handle");
  if (kind == Kind::kMotor && impl.motor_ids.size() >= hardware::kMaxMotors) {
    throw std::invalid_argument(std::string{impl.node.name()} + ": more than " +
                                std::to_string(hardware::kMaxMotors) +
                                " motors");
  }
  // Input-only nodes publish no request: the bridge reads one only from
  // subsystems that own actuators, and an unread topic is a graph error.
  if (IsOutput(kind) && !impl.has_outputs) {
    // hardware::RequestTopic(name), through the one registration the node
    // layer permits for writing hardware requests.
    impl.request = detail::NodeAccess::add_hardware_request(
        impl.node, sizeof(Packet), alignof(Packet), schema::Of<Packet>());
    impl.node.after_update([&impl] { impl.Flush(); });
    impl.has_outputs = true;
    impl.withheld_line =
        std::string{impl.node.name()} +
        ": held every output neutral: update() set one in a tick in which no "
        "talos::Target returned a target (REQ-SAFE-01); set each output from "
        "the target get() returned in that update(), never from a joystick "
        "or a value kept from an earlier tick\n";
  }
  if (kind == Kind::kMotor) {
    impl.motor_ids.push_back(id);
    impl.motor_devices.push_back(impl.devices.size());
  }
  {
    const std::lock_guard lock{impl.devices_growth};
    impl.devices.push_back({.kind = kind, .id = id, .name = std::string{name}});
  }
  if (kind == Kind::kMotor) {
    static_assert(hardware::kMaxMotors <= 32,
                  "motor_fault_mask is uint32_t and indexes motors by bit");
    static_assert(
        hardware::kMaxMotors <= std::numeric_limits<std::uint8_t>::max(),
        "Motor::hardware_index returns uint8_t");
    for (std::size_t i = 0; i < impl.config.hardware.motors.size(); ++i) {
      if (impl.config.hardware.motors[i].id == id) {
        impl.devices.back().motor_config = &impl.config.hardware.motors[i];
        impl.devices.back().hardware_index = static_cast<std::uint8_t>(i);
        break;
      }
    }
  } else if (kind == Kind::kCANdle) {
    for (std::size_t i = 0; i < impl.config.hardware.leds.size(); ++i) {
      if (impl.config.hardware.leds[i].id == id) {
        impl.devices.back().led_config = &impl.config.hardware.leds[i];
        break;
      }
    }
  }
  return impl.devices.size() - 1;
}

}  // namespace talos
