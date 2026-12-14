#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "bridge/bridge_status_generated.h"
#include "talOS/bridge/node.h"
#include "talOS/bridge/node_internal.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/protocol/frame.h"

namespace talos::hardware {
namespace {

// The SEND record's aux is the event loop's SendStatus
// (talOS/events/event_loop_base.h): 0 OK, 1 refused, 2 failed.
constexpr uint32_t kLogSendOk = 0;
constexpr uint32_t kLogSendRefused = 1;
constexpr uint32_t kLogSendFailed = 2;

}  // namespace

// /hw/status is read by talos::Node subscribers, which open every slot at
// 8-byte alignment (talos::kMessageAlignment). ipc::Publisher lays the slot out
// at alignof(Message), so the two agree only while this holds.
static_assert(alignof(bridge::BridgeStatus) == 8);
static_assert(
    sizeof(bridge::BridgeStatus) == 344,
    "BridgeStatus size changed; update tools/data_flow_sizes_test.cc");
// Each actuator-owning subsystem owns at least one such device.
static_assert(kMaxMotors + kMaxDigitalOutputs + kMaxPwmOutputs + kMaxLeds <=
                  kStatusMaskBits,
              "BridgeStatus masks are 32 bits wide");

// /hw/status carries the State's program value as is.
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::UNKNOWN) ==
              static_cast<uint8_t>(GatewayProgram::kUnknown));
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::ROBORIO) ==
              static_cast<uint8_t>(GatewayProgram::kRoboRio));
static_assert(
    static_cast<uint8_t>(bridge::GatewayProgram::ROBORIO_SIMULATION) ==
    static_cast<uint8_t>(GatewayProgram::kRoboRioSimulation));
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::SIM_GATEWAY) ==
              static_cast<uint8_t>(GatewayProgram::kSimGateway));
static_assert(bridge::GatewayProgram::MAX ==
                  bridge::GatewayProgram::SIM_GATEWAY &&
              kLastGatewayProgram == GatewayProgram::kSimGateway);

bool HardwareNode::Impl::AnswersRecentProbe(uint64_t echo_us,
                                            uint64_t now_us) const {
  if (echo_us == 0 || echo_us > now_us ||
      now_us - echo_us >= config_.command_timeout_us ||
      echo_us <= entering_probe_us_) {
    return false;
  }
  return std::find(recent_probes_us_.begin(), recent_probes_us_.end(),
                   echo_us) != recent_probes_us_.end();
}

bool HardwareNode::Impl::UnansweredBootPending(uint64_t now_us) const {
  return unanswered_boot_receipt_us_ &&
         ElapsedUs(now_us, *unanswered_boot_receipt_us_) <
             config_.command_timeout_us;
}

uint64_t HardwareNode::Impl::ProbeRetryUs(uint64_t now_us) const {
  return UnansweredBootPending(now_us) ? kProbePeriodUs : kProbeRetryUs;
}

bool HardwareNode::Impl::StateFresh(uint64_t now_us) const {
  if (!state_accepted_) return false;
  const uint64_t age_us = ElapsedUs(now_us, last_state_receipt_us_);
  return age_us < config_.command_timeout_us;
}

void HardwareNode::Impl::UpdateLinkReady(uint64_t now_us) {
  const bool ready = state_accepted_ && is_configured_ && StateFresh(now_us);
  if (ready && !link_ready_) {
    for (auto& [name, tracker] : subsystems_) {
      tracker.silence_from_us = now_us;
      tracker.transition_since_accepted = false;
    }
  }
  link_ready_ = ready;
}

bool HardwareNode::Impl::OwnerSilent(const SubsystemTracker& tracker,
                                     uint64_t now_us) const {
  if (!link_ready_ || !StateFresh(now_us) || !tracker.heard ||
      !tracker.silence_from_us) {
    return false;
  }
  const uint64_t from_us = *tracker.silence_from_us;
  return now_us > from_us && now_us - from_us > tracker.merge.timeout_us;
}

bridge::BridgeStatus HardwareNode::Status(uint64_t now_us) const {
  const Impl& s = *impl_;
  uint32_t timed_out_mask = 0;
  uint32_t bit = 0;
  // Owners silent past their owner timeout (OwnerSilent), not the merge's
  // timed_out, which every controller transition sets until the owner's
  // next request: the mask and the alert read the same rule.
  bool owner_silent = false;
  // subsystems_ is a std::map, so this walks the names in sorted order.
  for (const auto& [name, tracker] : s.subsystems_) {
    if (s.OwnerSilent(tracker, now_us)) {
      if (bit < kStatusMaskBits) timed_out_mask |= uint32_t{1} << bit;
      owner_silent = true;
    }
    ++bit;
  }
  uint32_t motor_fault_mask = 0;
  uint32_t forward_limit_mask = 0;
  uint32_t reverse_limit_mask = 0;
  for (std::size_t i = 0; i < s.config_.motors.size() && i < kStatusMaskBits;
       ++i) {
    for (std::size_t j = 0; j < s.latest_state_.motor_count; ++j) {
      const MotorSample& sample = s.latest_state_.motors[j];
      if (sample.id != s.config_.motors[i].id) continue;
      const uint32_t motor_bit = uint32_t{1} << i;
      if (!sample.valid || MotorFaulted(sample.fault_flags)) {
        motor_fault_mask |= motor_bit;
      }
      if (!sample.valid) continue;
      if ((sample.fault_flags & kMotorForwardHardLimitFlag) != 0) {
        forward_limit_mask |= motor_bit;
      }
      if ((sample.fault_flags & kMotorReverseHardLimitFlag) != 0) {
        reverse_limit_mask |= motor_bit;
      }
    }
  }
  const uint64_t state_age_us =
      s.state_accepted_ ? ElapsedUs(now_us, s.last_state_receipt_us_) : 0;
  const bool state_fresh = s.StateFresh(now_us);
  const bool hardware_fault = state_fresh && s.is_configured_ &&
                              (s.last_state_flags_ & kHardwareFault) != 0;
  const bool config_refused_enabled =
      state_fresh && !s.is_configured_ &&
      s.last_config_refusal_status_ == ConfigAckStatus::kBackendFailed &&
      std::string_view{s.last_config_refusal_reason_.data(),
                       s.last_config_refusal_reason_len_} ==
          kConfigRefusedEnabledReason;
  const bool protocol_mismatch =
      s.last_version_mismatch_us_.has_value() &&
      now_us >= *s.last_version_mismatch_us_ &&
      now_us - *s.last_version_mismatch_us_ <= s.config_.command_timeout_us;
  const uint16_t mismatched_protocol_version =
      protocol_mismatch ? s.mismatched_protocol_version_ : uint16_t{0};
  const bool clock_offset_valid =
      s.clock_.converged() && s.clock_.accuracy_valid();
  const bool clock_unsynced = state_fresh && !clock_offset_valid;
  const bool gateway_health_valid = state_fresh && s.gateway_health_valid_;
  const GatewayHealth& gw_health = s.latest_gateway_health_;
  const uint32_t rio_overrun_count =
      gateway_health_valid ? gw_health.loop_overrun_count : 0u;
  const uint32_t rio_max_tick_us =
      gateway_health_valid ? gw_health.max_tick_us : 0u;
  const uint32_t rio_watchdog_stall_count =
      gateway_health_valid ? gw_health.watchdog_stall_count : 0u;
  const uint32_t rio_neutral_send_failure_count =
      gateway_health_valid ? gw_health.neutral_send_failure_count : 0u;
  const uint32_t rio_restore_attempt_count =
      gateway_health_valid ? gw_health.restore_attempt_count : 0u;
  const uint32_t sensor_fault_mask =
      gateway_health_valid ? gw_health.sensor_fault_mask : 0u;
  const uint32_t encoder_fault_mask =
      gateway_health_valid ? gw_health.encoder_fault_mask : 0u;
  const uint32_t motor_unlicensed_mask =
      gateway_health_valid ? gw_health.motor_unlicensed_mask : 0u;
  const bool alert_warning_sensor_fault =
      gateway_health_valid &&
      (sensor_fault_mask != 0 || encoder_fault_mask != 0);
  const bool alert_warning_rio_overrun =
      gateway_health_valid &&
      (rio_overrun_count > 0 || rio_watchdog_stall_count > 0);
  const bool alert_error_motor_unlicensed =
      gateway_health_valid && motor_unlicensed_mask != 0;
  const HealthSample& health = s.latest_state_.health;
  const protocol::UdpStats& udp = s.peer_.stats();
  bridge::BridgeStatus status{
      s.states_received_,
      s.commands_sent_,
      s.identity_rejected_,
      s.ownership_rejected_,
      s.driver_station_packets_received_,
      state_age_us,
      timed_out_mask,
      static_cast<uint32_t>(s.subsystems_.size()),
      s.is_configured_,
      s.config_.commissioned,
      /*alert_error_link_lost=*/!state_fresh,
      /*alert_error_not_configured=*/!s.is_configured_,
      /*alert_error_uncommissioned=*/!s.config_.commissioned,
      /*alert_error_motor_fault=*/motor_fault_mask != 0,
      /*alert_warning_owner_timed_out=*/owner_silent,
      /*alert_warning_brownout=*/health.valid && health.brownout,
      s.clock_.boot_id(),
      s.clock_.accuracy_valid() ? s.clock_.bounded_offset_us()
                                : s.clock_.offset_us(),
      s.clock_.spread_us(),
      s.clock_.resets_count(),
      s.clock_.ignored_count(),
      static_cast<uint32_t>(s.clock_.window_count()),
      clock_offset_valid,
      health.valid,
      /*alert_error_hardware_fault=*/hardware_fault,
      /*alert_error_config_refused_enabled=*/config_refused_enabled,
      health.battery_v,
      health.brownout,
      /*alert_warning_can_bus_unread=*/false,  // can_buses_.Fill
      /*can_bus_count=*/0,
      /*alert_error_protocol_mismatch=*/protocol_mismatch,
      motor_fault_mask,
      forward_limit_mask,
      reverse_limit_mask,
      s.latest_state_.counters.rejected_command_count,
      s.latest_state_.counters.neutralized_motor_count,
      s.latest_state_.counters.apply_failure_count,
      s.latest_state_.counters.device_reset_count,
      static_cast<bridge::GatewayProgram>(s.latest_state_.build.program),
      s.latest_state_.build.dirty,
      protocol::kProtocolVersion,
      mismatched_protocol_version,
      s.latest_state_.build.revision,
      s.clock_.uncertainty_us(),
      s.clock_.round_trip_us(),
      s.socket_counters_.send_failures,
      s.socket_counters_.reopens,
      udp.sequence_gaps,
      udp.decode_failures,
      udp.send_would_block,
      /*alert_error_clock_unsynced=*/clock_unsynced,
      gateway_health_valid,
      alert_warning_sensor_fault,
      alert_warning_rio_overrun,
      alert_error_motor_unlicensed,
      rio_overrun_count,
      rio_max_tick_us,
      rio_watchdog_stall_count,
      rio_neutral_send_failure_count,
      rio_restore_attempt_count,
      sensor_fault_mask,
      encoder_fault_mask,
      motor_unlicensed_mask,
  };
  s.can_buses_.Fill(status);
  return status;
}

void HardwareNode::Impl::PublishStatusIfDue(const HardwareNode& node,
                                            uint64_t now_us) {
  // Bridge health, on the bridge clock. A State re-selects the clock exchange
  // as it arrives; through link silence this expires stale exchanges so the
  // status below never vouches for one.
  clock_.Expire(now_us);
  if (status_pub_ && (statuses_published_ == 0 ||
                      ElapsedUs(now_us, last_status_us_) >= kStatusPeriodUs)) {
    Publish(*status_pub_, kStatusSourceId, node.Status(now_us), now_us);
    ++statuses_published_;
    last_status_us_ = now_us;
  }
}

template <class M>
void HardwareNode::Impl::Publish(ipc::Publisher<M>& publisher,
                                 uint16_t source_id, const M& message,
                                 uint64_t now_us) {
  // RTMS stamps a publication with the Poller clock when not given one; the
  // stamp is taken here so the log can carry it.
  const event::MonotonicTime published = event::Poller::now();
  const WriteStatus status = publisher.write(message, published.nanos());
  if (!log_) return;
  std::uint32_t aux = kLogSendOk;
  if (status.result == WriteResult::BUFFER_FULL) {
    aux = kLogSendRefused;
  } else if (status.result != WriteResult::SUCCESS) {
    aux = kLogSendFailed;
  }
  const event::Context context{
      .event_time = event::MonotonicTime::from_nanos(
          static_cast<std::int64_t>(now_us * kNsPerUs)),
      .now = published,
  };
  log_->send(context, source_id,
             std::as_bytes(std::span{&message, std::size_t{1}}), aux,
             status.sequence);
  ReportLogFailure();
}

template void HardwareNode::Impl::Publish<Packet>(ipc::Publisher<Packet>&,
                                                  uint16_t, const Packet&,
                                                  uint64_t);
template void HardwareNode::Impl::Publish<bridge::BridgeStatus>(
    ipc::Publisher<bridge::BridgeStatus>&, uint16_t,
    const bridge::BridgeStatus&, uint64_t);
template void HardwareNode::Impl::Publish<::tuning::MotorTuningStatus>(
    ipc::Publisher<::tuning::MotorTuningStatus>&, uint16_t,
    const ::tuning::MotorTuningStatus&, uint64_t);

}  // namespace talos::hardware
