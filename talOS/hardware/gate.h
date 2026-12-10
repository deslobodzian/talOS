#pragma once

// Shared gating predicates for hardware-owning subsystem nodes, and the
// gateway's feedback age bound (FeedbackFresh) and per-motor drive rules
// (MotorMayDrive).
//
// Every subsystem node that turns hardware state into a command repeats the
// same preamble: accept the sample only if it is newer than the last one from
// the same boot and matches this node's config, then drive only when the
// gateway is ready and the latched target is fresh. Those copies drifted
// before (see rule 11 in ARCHITECTURE.md), so they live here as pure
// functions — no loop, no transport, no config file — where a loop-free test
// (gate_test.cc) pins their exact semantics for every node at once.
//
// What stays in the node: device presence (which samples a subsystem needs is
// node policy), the command law itself, and the state it publishes.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

// Relative, as in the rest of the gateway: the RoboRIO's GradleRIO build
// compiles gateway.cc with talOS/, not the repository root, on its path.
#include "feedback.h"
#include "messages.h"

namespace talos::hardware {

// Whether `next` should replace the last accepted state. Every sample is
// dropped when it carries another config id (zero accepts any, for standalone
// and simulation runs) or comes from a recently retired gateway boot
// (BootHistory::retired); beyond that, the first sample is accepted and later
// ones must not be stale or duplicate samples from the same boot.
inline bool AcceptState(bool have_prev, const State& prev, uint64_t config_id,
                        const State& next, bool boot_retired) {
  if (config_id != 0 && next.config_id != config_id) return false;
  if (boot_retired) return false;
  if (have_prev && next.boot_id == prev.boot_id &&
      next.sample_time_us <= prev.sample_time_us)
    return false;
  return true;
}

// Whether a motor's or CAN sensor's position or velocity sample `age_us` old
// still counts for actuation: younger than `command_timeout_us`, the bound a
// command, its State and a target are held to. A backend's unknown age
// (UINT32_MAX) never does. The gateway applies it to every such sample after
// Backend::Read.
inline bool FeedbackFresh(uint32_t age_us, uint64_t command_timeout_us) {
  return age_us != std::numeric_limits<uint32_t>::max() &&
         age_us < command_timeout_us;
}

// The gateway's per-motor rules, shared with testing::SimHardware. `motors`
// is the configuration in manifest order, the order of `state.motors`.
//
// Whether motor `i` follows a master whose sample is invalid in `state`: the
// gateway publishes such a follower's sample invalid too (MaskUnavailable).
inline bool MasterSampleInvalid(std::span<const MotorConfig> motors,
                                const State& state, std::size_t i) {
  const uint16_t master_id = motors[i].master_id;
  if (master_id == 0) return false;
  for (std::size_t j = 0; j < motors.size(); ++j) {
    if (motors[j].id == master_id) return !state.motors[j].valid;
  }
  return false;
}

// Whether motor `i`'s own sample, and its CANcoder's, is valid.
inline bool MotorFeedbackValid(std::span<const MotorConfig> motors,
                               const State& state, std::size_t i) {
  if (!state.motors[i].valid) return false;
  if (!UsesCANcoder(motors[i].feedback)) return true;
  for (std::size_t j = 0; j < state.sensor_count; ++j) {
    if (state.sensors[j].id == motors[i].feedback_sensor_id) {
      return state.sensors[j].valid;
    }
  }
  return false;
}

// Whether motor `i` may drive in `state`: MotorFeedbackValid for it and, for a
// follower, for its master (config refuses follower chains). A motor that may
// not is neutral from that tick and drives again only on a command observing
// a later State.
inline bool MotorMayDrive(std::span<const MotorConfig> motors,
                          const State& state, std::size_t i) {
  if (!MotorFeedbackValid(motors, state, i)) return false;
  const uint16_t master_id = motors[i].master_id;
  if (master_id == 0) return true;
  for (std::size_t j = 0; j < motors.size(); ++j) {
    if (motors[j].id == master_id) {
      return MotorFeedbackValid(motors, state, j);
    }
  }
  return false;
}

// Propagates invalid master samples to their followers in `state` (after every
// master and sensor has been masked; config refuses follower chains, so a
// master is never a follower), then visits every motor that may not drive in
// `state` (MotorMayDrive) with the earliest observation time that may drive it
// again (`state.sample_time_us + 1`).
//
// `on_follower_masked(std::size_t i)` runs for each follower invalidated here,
// after MarkInvalid zeroes its sample.
// `on_motor_unable(std::size_t i, uint64_t drives_from_us)` runs for each
// motor that may not drive in `state`.
template <typename OnFollowerMasked, typename OnMotorUnable>
inline void MaskFollowersAndDriveCutoffs(std::span<const MotorConfig> motors,
                                         State& state,
                                         OnFollowerMasked&& on_follower_masked,
                                         OnMotorUnable&& on_motor_unable) {
  const std::size_t count =
      motors.size() < state.motor_count ? motors.size() : state.motor_count;
  for (std::size_t i = 0; i < count; ++i) {
    if (MasterSampleInvalid(motors, state, i)) {
      MarkInvalid(state.motors[i]);
      on_follower_masked(i);
    }
  }
  const uint64_t drives_from_us = state.sample_time_us + 1;
  for (std::size_t i = 0; i < count; ++i) {
    if (!MotorMayDrive(motors, state, i)) {
      on_motor_unable(i, drives_from_us);
    }
  }
}

// Gateway::Accept's follower rule, shared with testing::SimHardware
// (REQ-SAFE-22): once every master's request is final, each follower's
// request becomes its master's mode with no demand, slot or feedforward of its
// own (a backend follows the master's output for a non-neutral follower
// request), or neutral while `may_drive(i)` is false for the follower. What
// the follower was sent itself is ignored. A follower whose master is not in
// `motors` keeps its request. `requests[i]` addresses `motors[i]`, and both
// spans have the same size; config refuses follower chains, so a master is
// never a follower and the result does not depend on manifest order.
//
// `may_drive(std::size_t i) -> bool` judges follower `i` alone: a master that
// may not drive reaches its followers through its own (neutral) request.
template <typename MayDrive>
inline void ResolveFollowers(std::span<const MotorConfig> motors,
                             std::span<MotorRequest> requests,
                             MayDrive&& may_drive) {
  for (std::size_t i = 0; i < requests.size(); ++i) {
    const auto master_id = motors[i].master_id;
    if (master_id == 0) continue;
    const bool valid = may_drive(i);
    for (std::size_t j = 0; j < requests.size(); ++j) {
      if (motors[j].id != master_id) continue;
      requests[i] =
          MotorRequest{motors[i].id, valid ? requests[j].mode : Mode::kNeutral};
      break;
    }
  }
}

// Whether a torque-current request may drive motor `m` (REQ-SAFE-43): `m` is a
// TalonFX with foc and a positive max_torque_current_a. For open-loop
// kTorqueCurrent, |demand| <= max_torque_current_a and feedforward_v == 0; for
// closed-loop torque-current modes, demand and feedforward_v are finite and
// |feedforward_v| <= max_torque_current_a (demand range is checked by
// Gateway::Accept). Gateway::Accept neutralizes a request that fails this rule,
// and PhoenixBackend::Apply sends NeutralOut for one that reaches it anyway.
// Does not govern a follower: Gateway resolves followers from their master.
inline bool TorqueCurrentAllowed(const MotorConfig& m, const MotorRequest& r) {
  if (m.controller != ControllerKind::kTalonFX || !m.foc ||
      !(m.max_torque_current_a > 0) || !IsTorqueCurrentMode(r.mode) ||
      !std::isfinite(r.demand) || !std::isfinite(r.feedforward_v)) {
    return false;
  }
  if (r.mode == Mode::kTorqueCurrent) {
    return std::abs(r.demand) <= m.max_torque_current_a && r.feedforward_v == 0;
  }
  return std::abs(r.feedforward_v) <= m.max_torque_current_a;
}

// Whether `c` drives no actuator: valid output counts, every addressed motor
// is kNeutral with valid slot and zero demand and feedforward (NaN fails the
// != 0.0 check), every digital output is false, every PWM output is kOff
// (a pulse of 0 is the centre pulse, which drives), and every LED is kOff.
inline bool CommandDrivesNothing(const Command& c) {
  if (c.count > c.motors.size() ||
      c.digital_output_count > c.digital_outputs.size() ||
      c.pwm_output_count > c.pwm_outputs.size() ||
      c.led_count > c.leds.size()) {
    return false;
  }
  constexpr uint8_t kMaxMotorSlot = 2;
  for (std::size_t i = 0; i < c.count; ++i) {
    const auto& r = c.motors[i];
    if (r.mode != Mode::kNeutral || r.slot > kMaxMotorSlot || r.demand != 0.0 ||
        r.feedforward_v != 0.0) {
      return false;
    }
  }
  for (std::size_t i = 0; i < c.digital_output_count; ++i) {
    if (c.digital_outputs[i].value) {
      return false;
    }
  }
  for (std::size_t i = 0; i < c.pwm_output_count; ++i) {
    if (c.pwm_outputs[i].mode != PwmMode::kOff) {
      return false;
    }
  }
  for (std::size_t i = 0; i < c.led_count; ++i) {
    if (c.leds[i].mode != LedMode::kOff) {
      return false;
    }
  }
  return true;
}

// Whether the gateway is ready to be commanded: configured and enabled, with
// no hardware fault latched.
inline bool GatewayReady(const State& state) {
  return (state.flags & (kConfigured | kEnabled)) == (kConfigured | kEnabled) &&
         !(state.flags & kHardwareFault);
}

// The neutral fallback: a command that echoes the state's identity words and
// addresses exactly `motor_ids`, leaving every mode at neutral with zero
// demand. A subsystem that cannot drive says stop this way rather than by
// going silent, so the gateway never holds a stale demand.
inline Command NeutralCommand(const State& state,
                              std::span<const uint16_t> motor_ids) {
  Command command;
  command.config_id = state.config_id;
  command.boot_id = state.boot_id;
  command.epoch = state.epoch;
  command.observed_time_us = state.sample_time_us;
  command.count = static_cast<uint16_t>(
      motor_ids.size() > kMaxMotors ? kMaxMotors : motor_ids.size());
  for (std::size_t i = 0; i < command.count; ++i)
    command.motors[i].id = motor_ids[i];
  return command;
}

}  // namespace talos::hardware
