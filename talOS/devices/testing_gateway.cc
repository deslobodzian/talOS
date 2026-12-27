#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing_internal.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/packet.h"
#include "talOS/protocol/types.h"

namespace talos::testing {
namespace {

using detail::SimAccess;
using hardware::Packet;

constexpr std::int64_t kNsPerUs = 1000;

std::uint64_t Micros(Time time) {
  return static_cast<std::uint64_t>(time.nanos() / kNsPerUs);
}

template <class Map>
void ResolveSlots(const std::vector<std::uint16_t>& ids, const Map& slot_map,
                  std::vector<std::uint16_t>& out) {
  for (const auto id : ids) {
    if (const auto it = slot_map.find(id); it != slot_map.end()) {
      out.push_back(it->second);
    }
  }
}

template <class PartialArr, class Map, class Assign>
void ForEachAddressed(const PartialArr& partial, std::size_t count,
                      const Map& slot_map, Assign&& assign) {
  for (std::size_t i = 0; i < count; ++i) {
    if (const auto it = slot_map.find(partial[i].id); it != slot_map.end()) {
      assign(it->second, partial[i]);
    }
  }
}

}  // namespace

// --- CommandMerger -----------------------------------------------------------

void CommandMerger::Initialize(const config::RobotConfig& config,
                               std::uint64_t config_id) {
  const auto& hw = config.hardware;
  full_cmd_ = hardware::Command{};
  full_cmd_.config_id = config_id;
  full_cmd_.count = static_cast<std::uint16_t>(hw.motors.size());
  full_cmd_.digital_output_count =
      static_cast<std::uint16_t>(hw.digital_outputs.size());
  full_cmd_.pwm_output_count =
      static_cast<std::uint16_t>(hw.pwm_outputs.size());
  full_cmd_.led_count = static_cast<std::uint16_t>(hw.leds.size());

  for (std::size_t i = 0; i < hw.motors.size(); ++i) {
    const std::uint16_t id = hw.motors[i].id;
    motor_slot_[id] = static_cast<std::uint16_t>(i);
    full_cmd_.motors[i] = hardware::MotorRequest{.id = id};
    raw_motors_[i] = hardware::MotorRequest{.id = id};
  }
  for (std::size_t i = 0; i < hw.digital_outputs.size(); ++i) {
    const std::uint16_t id = hw.digital_outputs[i].id;
    do_slot_[id] = static_cast<std::uint16_t>(i);
    full_cmd_.digital_outputs[i] = hardware::DigitalOutputRequest{.id = id};
    raw_dos_[i] = false;
  }
  for (std::size_t i = 0; i < hw.pwm_outputs.size(); ++i) {
    const std::uint16_t id = hw.pwm_outputs[i].id;
    pwm_slot_[id] = static_cast<std::uint16_t>(i);
    full_cmd_.pwm_outputs[i] = hardware::PwmRequest{.id = id};
    raw_pwms_[i] = hardware::PwmRequest{.id = id};
  }
  for (std::size_t i = 0; i < hw.leds.size(); ++i) {
    const std::uint16_t id = hw.leds[i].id;
    led_slot_[id] = static_cast<std::uint16_t>(i);
    full_cmd_.leds[i] = hardware::LedRequest{.id = id};
    raw_leds_[i] = hardware::LedRequest{.id = id};
  }

  for (const auto& [name, devices] : config.subsystems) {
    if (!devices.owns_actuators()) continue;
    std::uint32_t period_us = hw.period_us;
    if (const auto* table = talos::config::GetSubsystemTable(config, name)) {
      period_us =
          static_cast<std::uint32_t>((*table)["period_us"].value_or(period_us));
    }
    Owner owner{.topic = hardware::RequestTopic(name), .devices = devices};
    owner.merge.timeout_us =
        hardware::OwnerTimeoutUs(period_us, hw.command_timeout_us);
    ResolveSlots(devices.motors, motor_slot_, owner.motor_slots);
    ResolveSlots(devices.digital_outputs, do_slot_, owner.do_slots);
    ResolveSlots(devices.pwm_outputs, pwm_slot_, owner.pwm_slots);
    ResolveSlots(devices.leds, led_slot_, owner.led_slots);
    owners_.push_back(std::move(owner));
  }
}

bool CommandMerger::OwnsRequestDevices(const Owner& owner,
                                       const hardware::Command& partial) {
  const auto owns = [](const auto& owned, std::uint16_t id) {
    return std::find(owned.begin(), owned.end(), id) != owned.end();
  };
  for (std::size_t i = 0; i < partial.count; ++i) {
    if (!owns(owner.devices.motors, partial.motors[i].id)) return false;
  }
  for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
    if (!owns(owner.devices.digital_outputs, partial.digital_outputs[i].id)) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
    if (!owns(owner.devices.pwm_outputs, partial.pwm_outputs[i].id)) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.led_count; ++i) {
    if (!owns(owner.devices.leds, partial.leds[i].id)) return false;
  }
  return true;
}

void CommandMerger::NeutralizeOwner(const Owner& owner) {
  for (const auto slot : owner.motor_slots) {
    full_cmd_.motors[slot] =
        hardware::MotorRequest{.id = full_cmd_.motors[slot].id};
  }
  for (const auto slot : owner.do_slots) {
    full_cmd_.digital_outputs[slot].value = false;
  }
  for (const auto slot : owner.pwm_slots) {
    full_cmd_.pwm_outputs[slot] =
        hardware::PwmRequest{.id = full_cmd_.pwm_outputs[slot].id};
  }
  for (const auto slot : owner.led_slots) {
    full_cmd_.leds[slot] = hardware::LedRequest{.id = full_cmd_.leds[slot].id};
  }
}

void CommandMerger::NeutralizeAll() {
  for (std::size_t i = 0; i < full_cmd_.count; ++i) {
    full_cmd_.motors[i] = hardware::MotorRequest{.id = full_cmd_.motors[i].id};
  }
  for (std::size_t i = 0; i < full_cmd_.digital_output_count; ++i) {
    full_cmd_.digital_outputs[i].value = false;
  }
  for (std::size_t i = 0; i < full_cmd_.pwm_output_count; ++i) {
    full_cmd_.pwm_outputs[i] =
        hardware::PwmRequest{.id = full_cmd_.pwm_outputs[i].id};
  }
  for (std::size_t i = 0; i < full_cmd_.led_count; ++i) {
    full_cmd_.leds[i] = hardware::LedRequest{.id = full_cmd_.leds[i].id};
  }
}

void CommandMerger::Reset() {
  NeutralizeAll();
  for (auto& owner : owners_) owner.merge.Reset();
  last_had_active_ = false;
}

bool CommandMerger::MergePartial(Owner& owner, const hardware::Command& partial,
                                 std::uint64_t publish_time_us, bool healthy) {
  if (!OwnsRequestDevices(owner, partial)) return false;
  ForEachAddressed(
      partial.motors, partial.count, motor_slot_,
      [&](std::uint16_t slot, const auto& req) { raw_motors_[slot] = req; });
  ForEachAddressed(
      partial.digital_outputs, partial.digital_output_count, do_slot_,
      [&](std::uint16_t slot, const auto& req) { raw_dos_[slot] = req.value; });
  ForEachAddressed(
      partial.pwm_outputs, partial.pwm_output_count, pwm_slot_,
      [&](std::uint16_t slot, const auto& req) { raw_pwms_[slot] = req; });
  ForEachAddressed(
      partial.leds, partial.led_count, led_slot_,
      [&](std::uint16_t slot, const auto& req) { raw_leds_[slot] = req; });
  if (!healthy) return false;
  NeutralizeOwner(owner);
  ForEachAddressed(partial.motors, partial.count, motor_slot_,
                   [&](std::uint16_t slot, const auto& req) {
                     full_cmd_.motors[slot] = req;
                   });
  ForEachAddressed(partial.digital_outputs, partial.digital_output_count,
                   do_slot_, [&](std::uint16_t slot, const auto& req) {
                     full_cmd_.digital_outputs[slot] = req;
                   });
  ForEachAddressed(partial.pwm_outputs, partial.pwm_output_count, pwm_slot_,
                   [&](std::uint16_t slot, const auto& req) {
                     full_cmd_.pwm_outputs[slot] = req;
                   });
  ForEachAddressed(
      partial.leds, partial.led_count, led_slot_,
      [&](std::uint16_t slot, const auto& req) { full_cmd_.leds[slot] = req; });
  owner.merge.Accept(publish_time_us, partial.observed_time_us);
  return true;
}

std::optional<hardware::Command> CommandMerger::Finalize(
    std::uint64_t now_us, std::uint64_t boot_id, std::uint64_t gateway_epoch,
    std::uint64_t latest_sample_us, bool any_merged) {
  bool any_active = false;
  bool any_expired = false;
  for (auto& owner : owners_) {
    const bool was_timed_out = owner.merge.timed_out;
    if (owner.merge.Expire(now_us)) {
      if (!was_timed_out) {
        NeutralizeOwner(owner);
        any_expired = true;
      }
    } else {
      any_active = true;
    }
  }
  if (!any_merged && !any_expired) return std::nullopt;
  if (!any_active && !last_had_active_) return std::nullopt;

  full_cmd_.boot_id = boot_id;
  full_cmd_.epoch = gateway_epoch;
  if (const auto merged_obs = hardware::MergedObservationUs(
          owners_, [](const Owner& o) -> const hardware::MergeOwner& {
            return o.merge;
          })) {
    full_cmd_.observed_time_us = *merged_obs;
  } else {
    full_cmd_.observed_time_us = latest_sample_us;
  }
  last_had_active_ = any_active;
  return full_cmd_;
}

hardware::MotorRequest CommandMerger::RawMotor(std::uint16_t id) const {
  const auto it = motor_slot_.find(id);
  return it != motor_slot_.end() ? raw_motors_[it->second]
                                 : hardware::MotorRequest{.id = id};
}

bool CommandMerger::RawDigitalOutput(std::uint16_t id) const {
  const auto it = do_slot_.find(id);
  return it != do_slot_.end() ? raw_dos_[it->second] : false;
}

std::optional<double> CommandMerger::RawPwm(std::uint16_t id) const {
  const auto it = pwm_slot_.find(id);
  if (it == pwm_slot_.end()) return std::nullopt;
  const hardware::PwmRequest& req = raw_pwms_[it->second];
  if (req.mode == hardware::PwmMode::kOff) return std::nullopt;
  return req.output;
}

hardware::LedRequest CommandMerger::RawLed(std::uint16_t id) const {
  const auto it = led_slot_.find(id);
  return it != led_slot_.end() ? raw_leds_[it->second]
                               : hardware::LedRequest{.id = id};
}

// --- SimHardware::Impl -------------------------------------------------------

// The gateway clock, in its microseconds, `before` ago.
std::uint64_t SimHardware::Impl::GatewayUs(Duration before) const {
  const std::int64_t now_ns = sim.now().nanos();
  const std::int64_t offset_ns = gateway_offset.count();
  const std::int64_t before_ns = before.count();
  if ((offset_ns > 0 &&
       now_ns > std::numeric_limits<std::int64_t>::max() - offset_ns) ||
      (offset_ns < 0 &&
       now_ns < std::numeric_limits<std::int64_t>::min() - offset_ns)) {
    throw std::overflow_error("SimHardware: gateway clock overflow");
  }
  const std::int64_t clock_ns = now_ns + offset_ns;
  if ((before_ns > 0 &&
       clock_ns < std::numeric_limits<std::int64_t>::min() + before_ns) ||
      (before_ns < 0 &&
       clock_ns > std::numeric_limits<std::int64_t>::max() + before_ns) ||
      clock_ns - before_ns < 0) {
    throw std::overflow_error("SimHardware: gateway clock before 0");
  }
  return static_cast<std::uint64_t>((clock_ns - before_ns) / kNsPerUs);
}

// Drains each actuator subsystem's /hw/request/<name>, merges via
// CommandMerger, and submits any changed merged Command to the in-process
// hardware::Gateway.
void SimHardware::Impl::Collect() {
  const std::uint64_t timeout_us = config.hardware.command_timeout_us;
  const std::uint64_t external_epoch = ExternalEpoch(last_gateway_epoch);
  bool any_merged = false;
  for (auto& owner : merger.owners()) {
    const std::uint64_t count =
        SimAccess::message_count(sim, owner.topic, sizeof(Packet));
    for (; owner.cursor < count; ++owner.cursor) {
      Packet packet{};
      SimAccess::read_raw(sim, owner.topic, sizeof packet, owner.cursor,
                          &packet);
      hardware::Command command{};
      if (!hardware::Decode(packet.bytes(), command)) continue;
      if (command.config_id != config_id || command.boot_id != boot_id ||
          command.epoch != external_epoch ||
          !owner.merge.Admits(command.observed_time_us, latest_sample_us,
                              timeout_us)) {
        continue;
      }
      const std::uint64_t publish_us = Micros(SimAccess::publish_time(
          sim, owner.topic, sizeof packet, owner.cursor));
      if (merger.MergePartial(owner, command, publish_us, gateway_healthy)) {
        any_merged = true;
      }
    }
  }
  const auto merged =
      merger.Finalize(Micros(sim.now()), boot_id, last_gateway_epoch,
                      latest_sample_us, any_merged);
  if (merged && gateway && first_tick_done &&
      (enabled || hardware::CommandDrivesNothing(*merged))) {
    gateway->Accept(*merged, ++command_sequence, latest_sample_us);
  }
}

template <class Fn>
void SimHardware::Impl::PeekUnread(std::string_view node, Fn&& fn) const {
  const std::string topic = hardware::RequestTopic(node);
  const std::uint64_t timeout_us = config.hardware.command_timeout_us;
  const std::uint64_t external_epoch = ExternalEpoch(last_gateway_epoch);
  for (const auto& owner : merger.owners()) {
    if (owner.topic != topic) continue;
    const std::uint64_t count =
        SimAccess::message_count(sim, owner.topic, sizeof(Packet));
    for (std::uint64_t cursor = owner.cursor; cursor < count; ++cursor) {
      Packet packet{};
      SimAccess::read_raw(sim, owner.topic, sizeof packet, cursor, &packet);
      hardware::Command command{};
      if (!hardware::Decode(packet.bytes(), command)) continue;
      if (command.config_id != config_id || command.boot_id != boot_id ||
          command.epoch != external_epoch ||
          !owner.merge.Admits(command.observed_time_us, latest_sample_us,
                              timeout_us) ||
          !CommandMerger::OwnsRequestDevices(owner, command)) {
        continue;
      }
      fn(command);
    }
    break;
  }
}

hardware::MotorRequest SimHardware::Impl::RawMotor(std::string_view node,
                                                   std::uint16_t id) {
  if (physics == nullptr) {
    Collect();
    return merger.RawMotor(id);
  }
  hardware::MotorRequest out = merger.RawMotor(id);
  PeekUnread(node, [&](const hardware::Command& command) {
    for (std::size_t i = 0; i < command.count; ++i) {
      if (command.motors[i].id == id) out = command.motors[i];
    }
  });
  return out;
}

bool SimHardware::Impl::RawDigitalOutput(std::string_view node,
                                         std::uint16_t id) {
  if (physics == nullptr) {
    Collect();
    return merger.RawDigitalOutput(id);
  }
  bool out = merger.RawDigitalOutput(id);
  PeekUnread(node, [&](const hardware::Command& command) {
    for (std::size_t i = 0; i < command.digital_output_count; ++i) {
      if (command.digital_outputs[i].id == id) {
        out = command.digital_outputs[i].value;
      }
    }
  });
  return out;
}

std::optional<double> SimHardware::Impl::RawPwm(std::string_view node,
                                                std::uint16_t id) {
  if (physics == nullptr) {
    Collect();
    return merger.RawPwm(id);
  }
  std::optional<double> out = merger.RawPwm(id);
  PeekUnread(node, [&](const hardware::Command& command) {
    for (std::size_t i = 0; i < command.pwm_output_count; ++i) {
      if (command.pwm_outputs[i].id == id) {
        out = command.pwm_outputs[i].mode == hardware::PwmMode::kOff
                  ? std::nullopt
                  : std::optional<double>{command.pwm_outputs[i].output};
      }
    }
  });
  return out;
}

hardware::LedRequest SimHardware::Impl::RawLed(std::string_view node,
                                               std::uint16_t id) {
  if (physics == nullptr) {
    Collect();
    return merger.RawLed(id);
  }
  hardware::LedRequest out = merger.RawLed(id);
  PeekUnread(node, [&](const hardware::Command& command) {
    for (std::size_t i = 0; i < command.led_count; ++i) {
      if (command.leds[i].id == id) out = command.leds[i];
    }
  });
  return out;
}

void SimHardware::Impl::Publish() {
  if (!gateway) return;
  const bool enable_edge = first_tick_done && (enabled != last_ticked_enabled);
  // A physics plant moves under the last tick's command: like the RoboRIO it
  // takes a new one only once the tick has read its devices.
  const bool collect_after = enable_edge || physics != nullptr;
  if (!collect_after) Collect();
  const std::uint64_t sample_time_us = GatewayUs(latency);
  backend.SetSimNowUs(Micros(sim.now()));
  gateway->Tick(sample_time_us, enabled);
  if (!first_tick_done) {
    first_tick_done = true;
    epoch_bias = enabled ? 1 : 0;
  }
  last_ticked_enabled = enabled;

  hardware::State state = gateway->snapshot();
  gateway_healthy = (state.flags & hardware::kHardwareFault) == 0;
  if (state.epoch != last_gateway_epoch) {
    last_gateway_epoch = state.epoch;
    merger.Reset();
  }
  if (collect_after) Collect();
  state.epoch = ExternalEpoch(state.epoch);

  if (lost_states > 0) {
    // The RoboRIO samples the Driver Station mode every tick whether or not
    // the packet arrives, so a mode change inside an outage still starts a
    // new generation.
    if (ds_packet) ds_mode.Observe(ds_packet->fms.flags, sample_time_us);
    --lost_states;
    return;
  }
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
  sim.publish(hardware::kStateTopic, packet);
  ++states_sent;
  if (ds_packet) {
    driver_station::DriverStationData ds = *ds_packet;
    if (stamp_driver_station) stamp_driver_station(ds);
    PublishDriverStation(ds);
  }

  // In-process SimHardware knows the exact clock relation. Keep the normal
  // convergence gate, but publish truth rather than a one-way delay guess.
  if (clock.Observe(state.boot_id, state.sample_time_us, Micros(sim.now()),
                    /*answers_probe=*/true)) {
    latest_sample_us = state.sample_time_us;
  }
  can_buses.Observe(state);
  ::bridge::BridgeStatus status{
      states_sent,
      0,
      0,
      0,
      ds_packets_sent,
      0,
      0,
      0,
      true,
      true,   // commissioned, as under --sim
      false,  // alert_error_link_lost: a State goes with each status
      false,  // alert_error_not_configured
      false,  // alert_error_uncommissioned
      false,  // alert_error_motor_fault: the mask is 0
      false,  // alert_warning_owner_timed_out: timed_out_mask is 0
      state.health.valid && state.health.brownout,
      clock.boot_id(),
      -gateway_offset.count() / kNsPerUs,
      clock.spread_us(),
      clock.resets_count(),
      clock.ignored_count(),
      static_cast<std::uint32_t>(clock.window_count()),
      clock.converged(),
      state.health.valid,
      (state.flags & hardware::kHardwareFault) != 0,
      false,  // alert_error_config_refused_enabled
      state.health.battery_v,
      state.health.brownout,
      false,  // alert_warning_can_bus_unread: can_buses.Fill
      0,      // can_bus_count: can_buses.Fill
      false,  // alert_error_protocol_mismatch
      0,
      0,
      0,
      state.counters.rejected_command_count,
      state.counters.neutralized_motor_count,
      state.counters.apply_failure_count,
      state.counters.device_reset_count,
      static_cast<::bridge::GatewayProgram>(state.build.program),
      state.build.dirty,
      protocol::kProtocolVersion,
      0,  // mismatched_protocol_version_id
      state.build.revision,
      0,
      0,
      0,                                      // socket_send_failures_count
      0,                                      // socket_reopens_count
      0,                                      // state_sequence_gaps_count
      0,                                      // state_decode_failures_count
      0,                                      // socket_send_would_block_count
      states_sent > 0 && !clock.converged(),  // alert_error_clock_unsynced
      false,                                  // gateway_health_valid
      false,                                  // alert_warning_sensor_fault
      false,                                  // alert_warning_rio_overrun
      false,                                  // alert_error_motor_unlicensed
      0,                                      // rio_overrun_count
      0,                                      // rio_max_tick_us
      0,                                      // rio_watchdog_stall_count
      0,                                      // rio_neutral_send_failure_count
      0,                                      // rio_restore_attempt_count
      0,                                      // sensor_fault_mask
      0,                                      // encoder_fault_mask
      0};                                     // motor_unlicensed_mask
  can_buses.Fill(status);
  sim.publish(::bridge::topics::kStatus, status);
}

// The tick's packet, sampled at its State's sample time: a gateway samples
// the Driver Station at its tick's start, no later than that tick's State
// and after the last one's, which Target's enable-spell gate relies on
// (ARCHITECTURE.md "Two processors").
void SimHardware::Impl::PublishDriverStation(
    driver_station::DriverStationData data) {
  data.sample_time_us = GatewayUs(latency);
  data.boot_id = boot_id;
  ds_mode.Stamp(data);
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(driver_station::Encode(data, packet.data));
  if (packet.size == 0) {
    throw std::invalid_argument(
        "SimHardware: the Driver Station packet does not encode");
  }
  sim.publish(hardware::kDriverStationTopic, packet);
  ++ds_packets_sent;
}

}  // namespace talos::testing
