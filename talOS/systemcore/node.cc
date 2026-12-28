#include "talOS/systemcore/node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/config_error.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"
#include "talOS/protocol/types.h"
#include "talOS/systemcore/ds_adapter.h"

namespace talos::systemcore {
namespace {

constexpr uint16_t kStateSourceId = 0;
constexpr uint16_t kCommandSourceId = 1;
constexpr uint16_t kDriverStationSourceId = 2;
constexpr uint16_t kStatusSourceId = 3;

constexpr uint32_t kLogSendOk = 0;
constexpr uint32_t kLogSendRefused = 1;
constexpr uint32_t kLogSendFailed = 2;

constexpr uint64_t kNsPerUs = 1'000;
constexpr uint64_t kUsPerS = 1'000'000;
constexpr uint64_t kDefaultTickPeriodUs = 20'000;
constexpr uint64_t kMaxTickPeriodUs = 20'000;
constexpr uint64_t kStatusPeriodUs = 20'000;
constexpr uint64_t kIntrospectionPeriodUs = 250'000;
constexpr uint64_t kPrintStatusPeriodUs = 250'000;
constexpr uint64_t kWakeBudgetUs = 1'000;
constexpr uint64_t kMaxWaitUs = 10'000;
constexpr uint16_t kProbeMotorLogicalId = 1;
constexpr std::size_t kStatusMaskBits = 32;

static_assert(std::string_view{kNodeName} ==
              introspect::naming::kHardwareBridgeNode);

uint64_t GenerateNonZeroBootId() {
  std::random_device rng;
  uint64_t id = (static_cast<uint64_t>(rng()) << 32) | rng();
  if (id == 0) id = 1;
  return id;
}

uint64_t ElapsedUs(uint64_t now_us, uint64_t earlier_us) noexcept {
  return now_us >= earlier_us ? now_us - earlier_us : 0;
}

uint64_t SaturatingAdd(uint64_t a, uint64_t b) noexcept {
  return a > std::numeric_limits<uint64_t>::max() - b
             ? std::numeric_limits<uint64_t>::max()
             : a + b;
}

event::MonotonicTime UsToMonotonic(uint64_t at_us) noexcept {
  constexpr uint64_t kMaxUs =
      static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) / kNsPerUs;
  return event::MonotonicTime::from_nanos(
      static_cast<int64_t>(std::min(at_us, kMaxUs) * kNsPerUs));
}

std::optional<std::size_t> LookupSlot(
    const std::unordered_map<uint16_t, std::size_t>& index,
    uint16_t id) noexcept {
  const auto it = index.find(id);
  if (it == index.end()) return std::nullopt;
  return it->second;
}

}  // namespace

struct SubsystemTracker {
  std::string name;
  uint16_t source_id{0};
  uint32_t period_us{kDefaultTickPeriodUs};
  hardware::Devices devices;
  hardware::MergeOwner merge;
  std::vector<std::size_t> motor_slots;
  std::vector<std::size_t> digital_output_slots;
  std::vector<std::size_t> pwm_output_slots;
  std::vector<std::size_t> led_slots;
  bool heard{false};
  bool transition_since_accepted{false};
  std::optional<uint64_t> silence_from_us;
  uint64_t requests{0};
  std::unique_ptr<ipc::Subscriber<hardware::Packet>> subscriber;
};

struct SystemCoreNode::Impl {
  config::RobotConfig robot_config;
  hardware::Config hw_config;
  std::unique_ptr<SystemCoreHal> hal;
  SystemCoreNodeOptions options;

  uint64_t config_id{0};
  uint64_t boot_id{0};
  uint64_t tick_period_us{kDefaultTickPeriodUs};
  bool opened{false};
  bool hal_initialized{false};

  std::unique_ptr<hardware::Gateway> gateway;
  std::vector<SubsystemTracker> subsystems;
  std::unordered_map<uint16_t, std::size_t> motor_index;
  std::unordered_map<uint16_t, std::size_t> digital_output_index;
  std::unordered_map<uint16_t, std::size_t> pwm_output_index;
  std::unordered_map<uint16_t, std::size_t> led_index;

  std::unique_ptr<ipc::Publisher<hardware::Packet>> state_pub;
  std::unique_ptr<ipc::Publisher<hardware::Packet>> cmd_pub;
  std::unique_ptr<ipc::Publisher<hardware::Packet>> ds_pub;
  std::unique_ptr<ipc::Publisher<bridge::BridgeStatus>> status_pub;

  event::Manifest manifest;
  std::optional<introspect::NodeRegistration> registration;
  std::unique_ptr<event::log::LogWriter> log;
  std::optional<event::Poller> poller;

  driver_station::ModeTracker mode_tracker;
  driver_station::DriverStationData last_ds{};
  hardware::State last_state{};
  hardware::CanBusTable can_buses{0};
  hardware::Command full_cmd{};
  RawDsSnapshot last_raw_ds{};

  uint64_t last_epoch{0};
  uint64_t last_sample_time_us{0};
  uint64_t cmd_sequence{0};
  bool last_sent_had_active_subsystem{false};

  uint64_t states_published{0};
  uint64_t commands_published{0};
  uint64_t commands_accepted{0};
  uint64_t ds_packets_published{0};
  uint64_t statuses_published{0};
  uint64_t identity_rejected{0};
  uint64_t ownership_rejected{0};
  uint64_t last_state_us{0};
  uint64_t last_status_us{0};
  uint64_t last_introspection_us{0};
  uint64_t last_print_us{0};

  void IndexActuators() {
    const auto index_ids = [](auto& map, const auto& cfgs) {
      map.clear();
      for (std::size_t i = 0; i < cfgs.size(); ++i) map[cfgs[i].id] = i;
    };
    const auto map_slots = [](std::vector<std::size_t>& slots,
                              const auto& index, const auto& ids) {
      slots.clear();
      for (const uint16_t id : ids) {
        if (const auto slot = LookupSlot(index, id)) slots.push_back(*slot);
      }
    };
    index_ids(motor_index, hw_config.motors);
    index_ids(digital_output_index, hw_config.digital_outputs);
    index_ids(pwm_output_index, hw_config.pwm_outputs);
    index_ids(led_index, hw_config.leds);
    for (auto& tracker : subsystems) {
      map_slots(tracker.motor_slots, motor_index, tracker.devices.motors);
      map_slots(tracker.digital_output_slots, digital_output_index,
                tracker.devices.digital_outputs);
      map_slots(tracker.pwm_output_slots, pwm_output_index,
                tracker.devices.pwm_outputs);
      map_slots(tracker.led_slots, led_index, tracker.devices.leds);
    }
  }

  void InitFullCmdLayout() {
    full_cmd = hardware::Command{};
    full_cmd.config_id = config_id;
    full_cmd.boot_id = boot_id;
    full_cmd.count = static_cast<uint16_t>(
        std::min(hw_config.motors.size(), hardware::kMaxMotors));
    for (std::size_t i = 0; i < full_cmd.count; ++i) {
      full_cmd.motors[i].id = hw_config.motors[i].id;
    }
    full_cmd.digital_output_count = static_cast<uint16_t>(std::min(
        hw_config.digital_outputs.size(), hardware::kMaxDigitalOutputs));
    for (std::size_t i = 0; i < full_cmd.digital_output_count; ++i) {
      full_cmd.digital_outputs[i].id = hw_config.digital_outputs[i].id;
    }
    full_cmd.pwm_output_count = static_cast<uint16_t>(
        std::min(hw_config.pwm_outputs.size(), hardware::kMaxPwmOutputs));
    for (std::size_t i = 0; i < full_cmd.pwm_output_count; ++i) {
      full_cmd.pwm_outputs[i].id = hw_config.pwm_outputs[i].id;
    }
    full_cmd.led_count = static_cast<uint16_t>(
        std::min(hw_config.leds.size(), hardware::kMaxLeds));
    for (std::size_t i = 0; i < full_cmd.led_count; ++i) {
      full_cmd.leds[i].id = hw_config.leds[i].id;
    }
    NeutralizeAll();
  }

  void NeutralizeSubsystem(const SubsystemTracker& tracker) {
    for (const auto slot : tracker.motor_slots)
      full_cmd.motors[slot] = {.id = full_cmd.motors[slot].id};
    for (const auto slot : tracker.digital_output_slots)
      full_cmd.digital_outputs[slot].value = false;
    for (const auto slot : tracker.pwm_output_slots)
      full_cmd.pwm_outputs[slot] = {.id = full_cmd.pwm_outputs[slot].id};
    for (const auto slot : tracker.led_slots)
      full_cmd.leds[slot] = {.id = full_cmd.leds[slot].id};
  }

  void NeutralizeAll() {
    for (std::size_t i = 0; i < full_cmd.count; ++i)
      full_cmd.motors[i] = {.id = full_cmd.motors[i].id};
    for (std::size_t i = 0; i < full_cmd.digital_output_count; ++i)
      full_cmd.digital_outputs[i].value = false;
    for (std::size_t i = 0; i < full_cmd.pwm_output_count; ++i)
      full_cmd.pwm_outputs[i] = {.id = full_cmd.pwm_outputs[i].id};
    for (std::size_t i = 0; i < full_cmd.led_count; ++i)
      full_cmd.leds[i] = {.id = full_cmd.leds[i].id};
  }

  bool StateFresh(uint64_t now_us) const noexcept {
    return states_published > 0 &&
           ElapsedUs(now_us, last_state_us) < hw_config.command_timeout_us;
  }

  bool OwnerSilent(const SubsystemTracker& tracker,
                   uint64_t now_us) const noexcept {
    if (!StateFresh(now_us) || !tracker.heard || !tracker.silence_from_us) {
      return false;
    }
    const uint64_t from_us = *tracker.silence_from_us;
    return now_us > from_us && now_us - from_us > tracker.merge.timeout_us;
  }

  void InvalidateRequests(uint64_t now_us) {
    NeutralizeAll();
    for (auto& tracker : subsystems) {
      tracker.merge.Reset();
      if (!tracker.transition_since_accepted && !OwnerSilent(tracker, now_us)) {
        tracker.silence_from_us = now_us;
        tracker.transition_since_accepted = true;
      }
    }
    last_sent_had_active_subsystem = false;
  }

  bool OwnsRequestDevices(const SubsystemTracker& tracker,
                          const hardware::Command& partial) const noexcept {
    const auto owns = [](const auto& owned, uint16_t id) {
      return std::find(owned.begin(), owned.end(), id) != owned.end();
    };
    for (std::size_t i = 0; i < partial.count; ++i) {
      if (!owns(tracker.devices.motors, partial.motors[i].id)) return false;
    }
    for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
      if (!owns(tracker.devices.digital_outputs,
                partial.digital_outputs[i].id)) {
        return false;
      }
    }
    for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
      if (!owns(tracker.devices.pwm_outputs, partial.pwm_outputs[i].id)) {
        return false;
      }
    }
    for (std::size_t i = 0; i < partial.led_count; ++i) {
      if (!owns(tracker.devices.leds, partial.leds[i].id)) return false;
    }
    return true;
  }

  bool HasRequestIdentity(const SubsystemTracker& tracker,
                          const hardware::Command& partial) const noexcept {
    if (partial.config_id != config_id || partial.boot_id != boot_id ||
        partial.epoch != last_epoch) {
      return false;
    }
    return tracker.merge.Admits(partial.observed_time_us, last_sample_time_us,
                                hw_config.command_timeout_us);
  }

  bool IsSupersededNeutral(const SubsystemTracker& tracker,
                           const hardware::Command& partial) const noexcept {
    return partial.config_id == config_id && partial.boot_id == boot_id &&
           partial.epoch != 0 && partial.epoch < last_epoch &&
           !tracker.merge.seen &&
           tracker.merge.Admits(partial.observed_time_us, last_sample_time_us,
                                hw_config.command_timeout_us) &&
           OwnsRequestDevices(tracker, partial) &&
           hardware::CommandDrivesNothing(partial);
  }

  void MergeAndApplyCommands(uint64_t now_us) {
    std::size_t active_owner_count = 0;
    for (auto& tracker : subsystems) {
      std::optional<ipc::Received<hardware::Packet>> received;
      if (tracker.subscriber) received = tracker.subscriber->read_next();

      if (received) {
        ++tracker.requests;
        if (!tracker.heard) {
          tracker.heard = true;
          tracker.silence_from_us = now_us;
          tracker.transition_since_accepted = false;
        }
        hardware::Command partial{};
        if (hardware::Decode(received->message.bytes(), partial)) {
          if (!HasRequestIdentity(tracker, partial)) {
            if (!IsSupersededNeutral(tracker, partial)) {
              ++identity_rejected;
            }
          } else if (!OwnsRequestDevices(tracker, partial)) {
            ++ownership_rejected;
          } else {
            NeutralizeSubsystem(tracker);
            for (std::size_t i = 0; i < partial.count; ++i) {
              const auto& pm = partial.motors[i];
              if (const auto slot = LookupSlot(motor_index, pm.id)) {
                full_cmd.motors[*slot] = pm;
              }
            }
            for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
              const auto& pd = partial.digital_outputs[i];
              if (const auto slot = LookupSlot(digital_output_index, pd.id)) {
                full_cmd.digital_outputs[*slot] = pd;
              }
            }
            for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
              const auto& pp = partial.pwm_outputs[i];
              if (const auto slot = LookupSlot(pwm_output_index, pp.id)) {
                full_cmd.pwm_outputs[*slot] = pp;
              }
            }
            for (std::size_t i = 0; i < partial.led_count; ++i) {
              const auto& pl = partial.leds[i];
              if (const auto slot = LookupSlot(led_index, pl.id)) {
                full_cmd.leds[*slot] = pl;
              }
            }
            full_cmd.config_id = partial.config_id;
            full_cmd.boot_id = partial.boot_id;
            full_cmd.epoch = partial.epoch;
            tracker.merge.Accept(now_us, partial.observed_time_us);
            tracker.silence_from_us = now_us;
            tracker.transition_since_accepted = false;
          }
        }
      }

      if (tracker.merge.Expire(now_us)) {
        NeutralizeSubsystem(tracker);
      } else {
        ++active_owner_count;
      }
    }

    const bool any_subsystem_active = active_owner_count > 0;
    if (const auto merged = hardware::MergedObservationUs(
            subsystems,
            [](const SubsystemTracker& tracker) -> const hardware::MergeOwner& {
              return tracker.merge;
            })) {
      full_cmd.observed_time_us = *merged;
    }

    // When the final active owner times out, adopt the latest state header for
    // the all-neutral command so Gateway accepts it immediately instead of
    // waiting out command_timeout_us.
    if (!any_subsystem_active && last_sent_had_active_subsystem) {
      NeutralizeAll();
      full_cmd.config_id = config_id;
      full_cmd.boot_id = boot_id;
      full_cmd.epoch = last_epoch;
      full_cmd.observed_time_us = last_sample_time_us;
    }

    if (gateway && (any_subsystem_active || last_sent_had_active_subsystem)) {
      if (gateway->Accept(full_cmd, ++cmd_sequence, now_us)) {
        ++commands_accepted;
      }
      last_sent_had_active_subsystem = any_subsystem_active;
    } else {
      NeutralizeAll();
      full_cmd.config_id = config_id;
      full_cmd.boot_id = boot_id;
      full_cmd.epoch = last_epoch;
      full_cmd.observed_time_us = last_sample_time_us;
    }

    hardware::Packet cmd_pkt{};
    const std::size_t cmd_bytes = hardware::Encode(full_cmd, cmd_pkt.data);
    if (cmd_bytes > 0 && cmd_bytes <= cmd_pkt.data.size()) {
      cmd_pkt.size = static_cast<uint32_t>(cmd_bytes);
      Publish(*cmd_pub, kCommandSourceId, cmd_pkt, now_us);
      ++commands_published;
    }
  }

  void BuildManifest() {
    manifest.clear();
    const auto add = [this]<class M>(event::SourceKind kind,
                                     const std::string& name) {
      const auto id = static_cast<uint16_t>(manifest.size());
      manifest.push_back({
          .id = id,
          .kind = kind,
          .name = name,
          .message_bytes = static_cast<uint32_t>(sizeof(M)),
          .alignment = static_cast<uint32_t>(alignof(M)),
          .schema = schema::Of<M>(),
      });
      return id;
    };
    const auto add_packet = [&add](event::SourceKind kind,
                                   const std::string& name) {
      return add.template operator()<hardware::Packet>(kind, name);
    };

    add_packet(event::SourceKind::SENDER, hardware::kStateTopic);
    add_packet(event::SourceKind::SENDER, hardware::kCommandTopic);
    add_packet(event::SourceKind::SENDER, hardware::kDriverStationTopic);
    add.template operator()<bridge::BridgeStatus>(event::SourceKind::SENDER,
                                                  bridge::topics::kStatus);
    for (auto& sub : subsystems) {
      sub.source_id = add_packet(event::SourceKind::FETCHER,
                                 hardware::RequestTopic(sub.name));
    }
  }

  std::vector<introspect::EndpointAttribute> EndpointAttributes() const {
    return {
        {hardware::kCommandTopic, introspect::naming::kSourceFlagExternal},
    };
  }

  template <class M>
  void Publish(ipc::Publisher<M>& pub, uint16_t source_id, const M& msg,
               uint64_t now_us) {
    const event::MonotonicTime published = event::Poller::now();
    const WriteStatus ws = pub.write(msg, published.nanos());
    if (!log) return;
    uint32_t aux = kLogSendOk;
    if (ws.result == WriteResult::BUFFER_FULL) {
      aux = kLogSendRefused;
    } else if (ws.result != WriteResult::SUCCESS) {
      aux = kLogSendFailed;
    }
    const event::Context ctx{
        .event_time = UsToMonotonic(now_us),
        .now = published,
    };
    log->send(ctx, source_id, std::as_bytes(std::span{&msg, std::size_t{1}}),
              aux, ws.sequence);
  }

  void PublishIntrospection(uint64_t now_us) {
    if (!registration) return;
    registration->begin_sample();
    registration->heartbeat();
    uint64_t dispatches = states_published + commands_published +
                          ds_packets_published + statuses_published;
    for (const auto& sub : subsystems) {
      dispatches += sub.requests;
    }
    registration->set_dispatch_count(dispatches);
    const int64_t now_ns = UsToMonotonic(now_us).nanos();
    registration->set_source(kStateSourceId, states_published, 0,
                             states_published, now_ns, 0, 0);
    registration->set_source(kCommandSourceId, commands_published, 0,
                             commands_published, now_ns, 0, 0);
    registration->set_source(kDriverStationSourceId, ds_packets_published, 0,
                             ds_packets_published, now_ns, 0, 0);
    registration->set_source(kStatusSourceId, statuses_published, 0,
                             statuses_published, now_ns, 0, 0);
    for (const auto& sub : subsystems) {
      registration->set_source(sub.source_id, sub.requests, 0, sub.requests,
                               now_ns, 0, 0);
    }
    if (memory::LateLockRefused()) {
      registration->note_realtime_refused(process::kStepRingLock);
    }
    registration->end_sample();
  }

  void PrintStatusLine() const {
    const auto& fms = last_ds.fms;
    const auto& js0 = last_ds.joysticks[0];
    std::printf(
        "systemcore_node: ds=%d en=%d estop=%d out=%d comm=%d act=%d "
        "bat=%.2fV(%d) js0=%d",
        (fms.flags & driver_station::kDsAttached) != 0 ? 1 : 0,
        (fms.flags & driver_station::kEnabled) != 0 ? 1 : 0,
        (fms.flags & driver_station::kEStop) != 0 ? 1 : 0,
        last_raw_ds.outputs_enabled ? 1 : 0, hw_config.commissioned ? 1 : 0,
        (last_state.flags & hardware::StateFlags::kCommandActive) != 0 ? 1 : 0,
        last_state.health.battery_v, last_state.health.valid ? 1 : 0,
        js0.connected ? 1 : 0);
    const std::size_t count =
        std::min<std::size_t>(last_state.motor_count, hw_config.motors.size());
    for (std::size_t i = 0; i < count; ++i) {
      const auto& m = last_state.motors[i];
      const auto& cfg = hw_config.motors[i];
      std::printf(" m[can=%d v=%d pos=%.3f vel=%.2f %.1fV]", cfg.can_id,
                  m.valid ? 1 : 0, m.position_rot, m.velocity_rps, m.voltage);
    }
    std::printf("\n");
    std::fflush(stdout);
  }
};

SystemCoreNode::SystemCoreNode(config::RobotConfig robot_config,
                               std::unique_ptr<SystemCoreHal> hal,
                               SystemCoreNodeOptions options)
    : impl_{std::make_unique<Impl>()} {
  if (!hal) {
    throw std::invalid_argument("SystemCoreNode requires a non-null HAL");
  }
  Impl& s = *impl_;
  s.robot_config = std::move(robot_config);
  s.hw_config = s.robot_config.hardware;
  s.hal = std::move(hal);
  s.options = std::move(options);

  if (s.options.simulation) s.hw_config.commissioned = true;
  if (s.options.probe_motor.has_value()) {
    hardware::Config probe_cfg{};
    probe_cfg.period_us = s.hw_config.period_us;
    probe_cfg.command_timeout_us = s.hw_config.command_timeout_us;
    probe_cfg.status_hz = s.hw_config.status_hz;
    probe_cfg.commissioned = false;
    hardware::MotorConfig m{};
    m.id = kProbeMotorLogicalId;
    m.name = "probe_motor";
    m.bus = s.options.probe_motor->can_bus.empty()
                ? "can_s2"
                : s.options.probe_motor->can_bus;
    m.can_id = s.options.probe_motor->can_id;
    probe_cfg.motors.push_back(m);
    s.hw_config = std::move(probe_cfg);
  }

  s.config_id = hardware::ConfigurationId(s.hw_config);
  s.boot_id = GenerateNonZeroBootId();
  // Cap period at 20 ms so HAL_ObserveUserProgram stays well inside WPILib's
  // 50 ms Driver Station liveness bound.
  const uint64_t configured_period_us =
      s.hw_config.period_us > 0 ? s.hw_config.period_us : kDefaultTickPeriodUs;
  s.tick_period_us = std::min(configured_period_us, kMaxTickPeriodUs);

  s.InitFullCmdLayout();

  if (!s.options.probe_motor.has_value()) {
    for (const auto& [name, devs] : s.robot_config.subsystems) {
      if (!devs.owns_actuators()) continue;
      SubsystemTracker tracker;
      tracker.name = name;
      tracker.devices = devs;
      tracker.period_us = s.hw_config.period_us;
      if (const auto* tbl =
              talos::config::GetSubsystemTable(s.robot_config, name)) {
        tracker.period_us = static_cast<uint32_t>(
            (*tbl)["period_us"].value_or(s.hw_config.period_us));
      }
      tracker.merge.timeout_us = hardware::OwnerTimeoutUs(
          tracker.period_us, s.hw_config.command_timeout_us);
      s.subsystems.push_back(std::move(tracker));
    }
    std::sort(s.subsystems.begin(), s.subsystems.end(),
              [](const SubsystemTracker& a, const SubsystemTracker& b) {
                return a.name < b.name;
              });
  }
  s.IndexActuators();
}

SystemCoreNode::~SystemCoreNode() { Close(); }

introspect::Description SystemCoreNode::Describe() {
  impl_->BuildManifest();
  return introspect::DescribeManifest(kNodeName, kNodeTarget, impl_->manifest,
                                      MAX_SLOTS, impl_->EndpointAttributes());
}

bool SystemCoreNode::Open() {
  Impl& s = *impl_;
  if (s.opened) return true;

  // Claim the registry slot with kFlagConstructing before HAL/CAN FD bringup
  // so cold-boot Phoenix device configuration gets kConstructionTimeout (30 s)
  // rather than being killed by the 5 s startup heartbeat grace.
  try {
    s.registration.emplace(introspect::NodeRegistration::Identity{
        .name = kNodeName,
        .target = kNodeTarget,
        .session_id = s.options.session_id,
        .flags = static_cast<uint32_t>(
            introspect::kFlagConstructing |
            (s.options.simulation ? introspect::kFlagSimulation : 0u)),
    });
  } catch (const std::exception& e) {
    std::fprintf(stderr, "systemcore_node: node registry unavailable: %s\n",
                 e.what());
  }
  std::jthread construct_beat;
  if (s.registration) {
    construct_beat = std::jthread([&s](std::stop_token stop) {
      while (!stop.stop_requested()) {
        s.registration->heartbeat();
        std::this_thread::sleep_for(std::chrono::milliseconds{50});
      }
    });
  }

  s.hal->SetCanS2FdEnabled(s.robot_config.systemcore_can_s2_fd);

  std::string hal_error;
  if (!s.hal->Init(&hal_error)) {
    construct_beat.request_stop();
    if (construct_beat.joinable()) construct_beat.join();
    s.registration.reset();
    std::fprintf(stderr, "systemcore_node: HAL init failed: %s\n",
                 hal_error.c_str());
    return false;
  }
  s.hal_initialized = true;

  s.gateway = std::make_unique<hardware::Gateway>(s.hw_config, s.hal->backend(),
                                                  s.boot_id);
  if (const auto& err = s.gateway->config_error(); err.has_value()) {
    std::fprintf(stderr, "systemcore_node: gateway config error: %s\n",
                 hardware::FormatConfigError(*err).c_str());
  }
  s.last_state = s.gateway->snapshot();
  s.can_buses = hardware::CanBusTable{s.config_id};
  s.can_buses.Observe(s.last_state);
  s.last_epoch = s.last_state.epoch;
  s.last_sample_time_us = s.last_state.sample_time_us;

  s.state_pub =
      std::make_unique<ipc::Publisher<hardware::Packet>>(hardware::kStateTopic);
  s.cmd_pub = std::make_unique<ipc::Publisher<hardware::Packet>>(
      hardware::kCommandTopic);
  s.ds_pub = std::make_unique<ipc::Publisher<hardware::Packet>>(
      hardware::kDriverStationTopic);
  s.status_pub = std::make_unique<ipc::Publisher<bridge::BridgeStatus>>(
      bridge::topics::kStatus);

  for (auto& sub : s.subsystems) {
    sub.subscriber = std::make_unique<ipc::Subscriber<hardware::Packet>>(
        hardware::RequestTopic(sub.name),
        RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST});
  }

  s.BuildManifest();
  if (!s.options.log_path.empty()) {
    event::log::LogWriter::Options log_opts;
    log_opts.max_bytes = s.options.log_max_bytes;
    log_opts.window = s.options.log_window;
    s.log = std::make_unique<event::log::LogWriter>(
        s.options.log_path, kNodeName, log_opts, s.options.session_id);
    s.log->start(s.manifest, event::Poller::now());
  }

  construct_beat.request_stop();
  if (construct_beat.joinable()) construct_beat.join();
  if (s.registration) {
    auto& reg = *s.registration;
    reg.publish(s.manifest, s.EndpointAttributes());
    if (s.log) {
      const introspect::NodeRegistration::FlagsWord row = reg.flags_word();
      s.log->set_gap_flags({.flags = row.flags,
                            .bit = introspect::kFlagLogGap,
                            .owner = row.generation,
                            .expected = row.claimed});
    }
    reg.activate();
  }

  s.opened = true;
  return true;
}

void SystemCoreNode::Tick(uint64_t now_us) {
  Impl& s = *impl_;
  if (!s.opened || !s.gateway) return;

  // 1. Poll Driver Station (refreshes + echoes HAL_ObserveUserProgram + checks
  // OS /dev/mrccan/enabledro latch). Fail closed if DS poll fails.
  RawDsSnapshot raw_ds{};
  const bool ds_ok = s.hal->PollDriverStation(raw_ds);
  if (ds_ok) {
    s.last_raw_ds = raw_ds;
    s.last_ds = ConvertDriverStation(raw_ds, s.boot_id, now_us, s.mode_tracker);
    hardware::Packet ds_pkt{};
    const std::size_t encoded = driver_station::Encode(s.last_ds, ds_pkt.data);
    if (encoded > 0 && encoded <= ds_pkt.data.size()) {
      ds_pkt.size = static_cast<uint32_t>(encoded);
      s.Publish(*s.ds_pub, kDriverStationSourceId, ds_pkt, now_us);
      ++s.ds_packets_published;
    }
  } else {
    s.last_raw_ds.enabled = false;
    s.last_raw_ds.outputs_enabled = false;
  }

  const bool ds_enabled = ds_ok && raw_ds.ds_attached && raw_ds.enabled &&
                          !raw_ds.estop && raw_ds.outputs_enabled;

  // 2. Advance Gateway: reads sensors/motors, enforces DS enable edge, checks
  // command expiry, polls resets/restores, and neutralizes whenever inactive.
  s.gateway->Tick(now_us, ds_enabled);
  const hardware::State pre_accept = s.gateway->snapshot();
  if (pre_accept.epoch != s.last_epoch) {
    s.last_epoch = pre_accept.epoch;
    s.InvalidateRequests(now_us);
  }
  s.last_sample_time_us = pre_accept.sample_time_us;

  // 3. Merge validated subsystem requests and submit through Gateway::Accept.
  s.MergeAndApplyCommands(now_us);

  // 4. Snapshot and publish post-Accept HardwareState so kCommandActive,
  // counters, and any apply-fault epoch increment are visible immediately.
  s.last_state = s.gateway->snapshot();
  s.can_buses.Observe(s.last_state);
  if (s.last_state.epoch != s.last_epoch) {
    s.last_epoch = s.last_state.epoch;
    s.InvalidateRequests(now_us);
  }
  s.last_sample_time_us = s.last_state.sample_time_us;

  hardware::Packet state_pkt{};
  const std::size_t state_bytes =
      hardware::Encode(s.last_state, state_pkt.data);
  if (state_bytes > 0 && state_bytes <= state_pkt.data.size()) {
    state_pkt.size = static_cast<uint32_t>(state_bytes);
    s.Publish(*s.state_pub, kStateSourceId, state_pkt, now_us);
    ++s.states_published;
    s.last_state_us = now_us;
  }

  if (s.statuses_published == 0 ||
      ElapsedUs(now_us, s.last_status_us) >= kStatusPeriodUs) {
    s.Publish(*s.status_pub, kStatusSourceId, Status(now_us), now_us);
    ++s.statuses_published;
    s.last_status_us = now_us;
  }

  if (s.last_introspection_us == 0 ||
      ElapsedUs(now_us, s.last_introspection_us) >= kIntrospectionPeriodUs) {
    s.PublishIntrospection(now_us);
    s.last_introspection_us = now_us;
  }

  if (s.options.print_status &&
      (s.last_print_us == 0 ||
       ElapsedUs(now_us, s.last_print_us) >= kPrintStatusPeriodUs)) {
    s.PrintStatusLine();
    s.last_print_us = now_us;
  }
}

int SystemCoreNode::Run(int duration_s) {
  Impl& s = *impl_;
  if (!s.opened) return 1;

  process::InstallStopHandlers();
  process::RealtimeOutcome realtime{.tier = process::LoopTier::kBridge};
  if (process::RealtimeRequested(s.options.simulation)) {
    realtime = process::ConfigureRealtime(
        {.period = std::chrono::microseconds{kWakeBudgetUs},
         .tier = realtime.tier});
  }
  if (s.registration) s.registration->set_realtime(realtime);

  try {
    s.poller.emplace();
    const int stop_fd = process::StopFd();
    if (stop_fd >= 0) {
      s.poller->add_fd(stop_fd);
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "systemcore_node: poller unavailable (%s)\n",
                 e.what());
    s.poller.reset();
  }

  const auto clock_us = [] {
    return static_cast<uint64_t>(event::Poller::now().nanos() / kNsPerUs);
  };
  const uint64_t start_us = clock_us();
  const uint64_t end_us =
      duration_s > 0
          ? SaturatingAdd(start_us, static_cast<uint64_t>(duration_s) * kUsPerS)
          : std::numeric_limits<uint64_t>::max();
  uint64_t next_tick_us = start_us;

  while (!process::stop_requested.load()) {
    const uint64_t now_us = clock_us();
    if (now_us >= end_us) break;
    if (now_us >= next_tick_us) {
      Tick(now_us);
      next_tick_us = SaturatingAdd(now_us, s.tick_period_us);
    }
    const uint64_t wake_us =
        std::min({next_tick_us, end_us, SaturatingAdd(now_us, kMaxWaitUs)});
    if (wake_us <= now_us) continue;
    if (s.poller) {
      static_cast<void>(s.poller->wait_until(UsToMonotonic(wake_us)));
      if (process::StopFd() >= 0 &&
          s.poller->reported_readable(process::StopFd())) {
        static_cast<void>(process::ConsumeStopWake());
      }
    }
  }

  Close();
  std::printf(
      "systemcore_node: states=%llu commands_accepted=%llu ds_packets=%llu\n",
      static_cast<unsigned long long>(s.states_published),
      static_cast<unsigned long long>(s.commands_accepted),
      static_cast<unsigned long long>(s.ds_packets_published));
  return 0;
}

void SystemCoreNode::Close() {
  Impl& s = *impl_;
  const uint64_t now_us =
      static_cast<uint64_t>(event::Poller::now().nanos() / kNsPerUs);
  if (s.gateway) {
    s.gateway->Tick(now_us, /*driver_station_enabled=*/false);
    s.gateway.reset();
  }
  if (s.hal_initialized) {
    s.hal->backend().Neutral();
    s.hal->Shutdown();
    s.hal_initialized = false;
  }
  s.poller.reset();
  if (s.opened) {
    s.PublishIntrospection(now_us);
    if (s.registration) s.registration->mark_quiesced();
    s.opened = false;
  }
  s.log.reset();
}

uint64_t SystemCoreNode::states_published() const { return impl_->states_published; }
uint64_t SystemCoreNode::commands_accepted() const { return impl_->commands_accepted; }
uint64_t SystemCoreNode::ds_packets_published() const { return impl_->ds_packets_published; }
uint64_t SystemCoreNode::identity_rejected() const { return impl_->identity_rejected; }
uint64_t SystemCoreNode::ownership_rejected() const { return impl_->ownership_rejected; }
const hardware::State& SystemCoreNode::last_state() const { return impl_->last_state; }
const driver_station::DriverStationData& SystemCoreNode::last_ds() const { return impl_->last_ds; }

bridge::BridgeStatus SystemCoreNode::Status(uint64_t now_us) const {
  const Impl& s = *impl_;
  const uint64_t state_age_us =
      s.states_published > 0 ? ElapsedUs(now_us, s.last_state_us) : 0;
  const bool link_lost = !s.StateFresh(now_us);
  const bool configured = s.gateway && s.gateway->configured();
  const bool commissioned = s.hw_config.commissioned;
  const bool hardware_fault =
      configured &&
      (s.last_state.flags & hardware::StateFlags::kHardwareFault) != 0;

  uint32_t timed_out_mask = 0;
  bool owner_silent = false;
  for (std::size_t i = 0; i < s.subsystems.size(); ++i) {
    if (s.OwnerSilent(s.subsystems[i], now_us)) {
      if (i < kStatusMaskBits) timed_out_mask |= (uint32_t{1} << i);
      owner_silent = true;
    }
  }

  uint32_t motor_fault_mask = 0;
  uint32_t forward_limit_mask = 0;
  uint32_t reverse_limit_mask = 0;
  for (std::size_t i = 0; i < s.last_state.motor_count && i < kStatusMaskBits;
       ++i) {
    const auto& m = s.last_state.motors[i];
    const uint32_t bit = uint32_t{1} << i;
    if (!m.valid || hardware::MotorFaulted(m.fault_flags)) {
      motor_fault_mask |= bit;
    }
    if (!m.valid) continue;
    if ((m.fault_flags & hardware::kMotorForwardHardLimitFlag) != 0) {
      forward_limit_mask |= bit;
    }
    if ((m.fault_flags & hardware::kMotorReverseHardLimitFlag) != 0) {
      reverse_limit_mask |= bit;
    }
  }

  const hardware::BackendHealth backend_health =
      s.hal ? s.hal->backend().Health() : hardware::BackendHealth{};
  uint32_t sensor_fault_mask = backend_health.sensor_fault_mask;
  for (std::size_t i = 0; i < s.last_state.sensor_count && i < kStatusMaskBits;
       ++i) {
    if (!s.last_state.sensors[i].valid) {
      sensor_fault_mask |= (uint32_t{1} << i);
    }
  }

  const bool health_valid = s.last_state.health.valid;
  const bool brownout = health_valid && s.last_state.health.brownout;
  bridge::BridgeStatus status{
      s.states_published,
      s.commands_published,
      s.identity_rejected,
      s.ownership_rejected,
      s.ds_packets_published,
      state_age_us,
      timed_out_mask,
      static_cast<uint32_t>(s.subsystems.size()),
      configured,
      commissioned,
      /*alert_error_link_lost=*/link_lost,
      /*alert_error_not_configured=*/!configured,
      /*alert_error_uncommissioned=*/!commissioned,
      /*alert_error_motor_fault=*/motor_fault_mask != 0,
      /*alert_warning_owner_timed_out=*/owner_silent,
      /*alert_warning_brownout=*/brownout,
      /*clock_boot_id=*/s.boot_id,
      /*clock_offset_us=*/0, /*clock_offset_spread_us=*/0,
      /*clock_resets_count=*/0, /*clock_ignored_count=*/0,
      /*clock_window_count=*/1, /*clock_offset_valid=*/true,
      /*health_valid=*/health_valid,
      /*alert_error_hardware_fault=*/hardware_fault,
      /*alert_error_config_refused_enabled=*/false,
      /*battery_v=*/health_valid ? s.last_state.health.battery_v : 0.0,
      /*brownout=*/brownout,
      /*alert_warning_can_bus_unread=*/false,  // filled by s.can_buses.Fill
      /*can_bus_count=*/0,                     // filled by s.can_buses.Fill
      /*alert_error_protocol_mismatch=*/false,
      motor_fault_mask, forward_limit_mask, reverse_limit_mask,
      s.last_state.counters.rejected_command_count,
      s.last_state.counters.neutralized_motor_count,
      s.last_state.counters.apply_failure_count,
      s.last_state.counters.device_reset_count,
      /*gateway_program=*/bridge::GatewayProgram::UNKNOWN,
      /*gateway_build_dirty=*/false,
      /*protocol_version_id=*/protocol::kProtocolVersion,
      /*mismatched_protocol_version_id=*/0, /*gateway_build_id=*/0,
      /*clock_offset_uncertainty_us=*/0, /*clock_min_round_trip_us=*/0,
      /*socket_send_failures_count=*/0, /*socket_reopens_count=*/0,
      /*state_sequence_gaps_count=*/0, /*state_decode_failures_count=*/0,
      /*socket_send_would_block_count=*/0, /*alert_error_clock_unsynced=*/false,
      /*gateway_health_valid=*/configured,
      /*alert_warning_sensor_fault=*/
      (sensor_fault_mask != 0 || backend_health.encoder_fault_mask != 0),
      /*alert_warning_rio_overrun=*/false,
      /*alert_error_motor_unlicensed=*/
      backend_health.motor_unlicensed_mask != 0,
      /*rio_overrun_count=*/0, /*rio_max_tick_us=*/0,
      /*rio_watchdog_stall_count=*/0,
      backend_health.neutral_send_failure_count,
      s.gateway ? s.gateway->restore_attempt_count() : 0u,
      sensor_fault_mask,
      backend_health.encoder_fault_mask,
      backend_health.motor_unlicensed_mask,
  };
  s.can_buses.Fill(status);
  return status;
}

}  // namespace talos::systemcore
