#pragma once

// talos::mechanisms::PositionMechanism: one motor driven to a position on its
// controller's motion-magic (or plain position) loop. An elevator, arm, hood,
// wrist or turret, configured rather than written.
//
//   class Arm {
//    public:
//     explicit Arm(talos::Node& node)
//         : arm_{node, "arm"}, target_{node},
//           state_{node.publish<control::PositionState>("state")} {}
//     void update() {
//       if (const control::PositionTarget* t = target_.get()) {
//         arm_.set_goal(t->position_rot(), t->feedforward_v());
//       } else {
//         arm_.stop();
//       }
//       arm_.update();
//       state_.send(arm_.state());
//     }
//    private:
//     talos::mechanisms::PositionMechanism arm_;
//     talos::Target<control::PositionTarget> target_;
//     talos::Publisher<control::PositionState> state_;
//   };
//
// The motor is [motors.<name>]; the parameters are the [<name>] table of the
// subsystem (keys and units in talOS/mechanisms/README.md). Positions are
// mechanism rotations, as the motor reports them (the controller applies
// sensor_to_mechanism_ratio), in the motor's position frame: an absolute-frame
// motor's from the first state, a rezero-frame motor's once homing has set it
// (Motor::rezero, Motor::zeroed). A device reset or RoboRIO reboot that drops
// the zero sends the mechanism back to homing.
//
// Safety is the framework's: set_goal(), hold() and stop() are this tick's
// request, accepted only inside the node's update() (std::logic_error
// otherwise, as a Motor setter throws) and consumed by this tick's update();
// a tick without set_goal() or hold() drives nothing, so the devices layer
// sends the motor neutral, and a request whose tick ended without update()
// is dropped. Call set_goal() only with a live talos::Target (non-null
// get()). The library adds a latched fault on top: once faulted it drives
// nothing until clear_fault() or a Driver Station disable.

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/tuning.h"
#include "talOS/mechanisms/params.h"
#include "talOS/node/node.h"
#include "talOS/units/units.h"

namespace talos::mechanisms {

// What the mechanism is doing, as of the last update().
enum class PositionPhase : std::uint8_t {
  kUnhomed,  // no position frame yet, and not driving home this tick
             // (no goal, or hold(): only set_goal() starts homing)
  kHoming,   // homing on a live goal this tick: driving homing_v toward
             // home, or (limit switch) neutral while the mechanism comes to
             // rest after the switch set the frame (driving() tells which)
  kReady,    // homed, no goal this tick (neutral)
  kMoving,   // driving to a goal, not yet at it
  kAtGoal,   // within tolerance_rot of the goal for at_goal_debounce_us
  kFaulted,  // latched neutral until clear_fault() or a Driver Station disable
};

enum class PositionFault : std::uint8_t {
  kNone,
  kHomingTimeout,  // homing pushed for homing_timeout_us without finding home
  kHomingStall,    // limit-switch homing pushed a still mechanism
  kSwitchStuck,    // the home switch reads closed well away from home
  kStall,          // short of the goal and not moving for stall_time_us
  kMoveTimeout,    // outside tolerance_rot of one goal for move_timeout_us
};

enum class Homing : std::uint8_t {
  kNone,         // the motor's frame is absolute (position_frame)
  kLimitSwitch,  // drive homing_v until the switch reads closed
  kStall,        // drive homing_v until the mechanism stops at a hard stop
  kAbsolute,     // take the position from a CANcoder, no motion
};

enum class Gravity : std::uint8_t {
  kElevator,  // constant gravity_v
  kArm,       // gravity_v * cos(position - gravity_zero_rot), in turns
};

class PositionMechanism {
 public:
  // Opens [motors.<name>] (and the switch or CANcoder the config names) and
  // reads [<name>]. Throws std::invalid_argument, naming the key, on a
  // missing or invalid parameter.
  PositionMechanism(Node& node, std::string_view name);

  // This tick's request (the last call before update() wins).
  // Drive to `position_rot` (mechanism rotations), with `feedforward_v`
  // added to the gravity term. A non-finite value drives nothing.
  void set_goal(double position_rot, double feedforward_v = 0);
  // The same goal in configured units (position_rot * units_per_rot).
  void set_goal_units(double position_units, double feedforward_v = 0);
  // The same goal with units: set_goal(45_deg), of the mechanism.
  void set_goal(units::turn_t position,
                units::volt_t feedforward = units::volt_t{0}) {
    set_goal(position.value(), feedforward.value());
  }
  // The same goal as a distance, set_goal(0.6_m), for an elevator or other
  // linear mechanism. Needs travel_per_rot_m, the distance moved per mechanism
  // rotation (std::logic_error naming the key without it).
  void set_goal(units::meter_t travel,
                units::volt_t feedforward = units::volt_t{0});
  // Drive to the position held when this run of hold() calls began, or,
  // when HardwareLink::output_interruptions() advances (a gateway boot or
  // epoch change or a request gap past the node's owner timeout: the motor
  // may have gone neutral), to where the mechanism is when that is more than
  // tolerance_rot from it. On an unhomed mechanism it is neutral and never
  // starts homing.
  void hold(double feedforward_v = 0);
  // Drive nothing: neutral. The same as not calling set_goal()/hold().
  void stop();

  // Applies this tick's request. Call once from the owning node's update().
  void update();
  // Leaves kFaulted (inside update(), like a request). A Driver Station
  // disable does the same and also restarts the homing run.
  void clear_fault();

  PositionPhase phase() const { return phase_; }
  PositionFault fault() const { return fault_; }
  // Homing is complete: always for homing = "none", else Motor::zeroed(),
  // and for a limit switch only once the mechanism has come to rest after
  // the switch set the frame (see settle()).
  bool homed() const;
  // Within tolerance_rot of this tick's goal_rot() (kAtGoal) on a position
  // sample whose Motor::position_age() plus HardwareLink::age() is at most
  // ReadinessAgeBound (an unknown or older age drops at_goal and restarts
  // at_goal_debounce_us), not of what the owner asked for: under hold() that
  // is the latch, so at the mechanism's own position, a sagged one after a
  // re-latch included. To act on reaching a particular position, also compare
  // goal_rot() with it.
  bool at_goal() const { return phase_ == PositionPhase::kAtGoal; }
  // An output (a goal, or homing) went out this tick.
  bool driving() const { return driving_; }
  bool connected() const { return connected_; }
  double position_rot() const { return position_rot_; }
  double position_units() const { return position_rot_ * units_per_rot_; }
  units::turn_t position() const { return units::turn_t{position_rot_}; }
  // The position as a distance. Needs travel_per_rot_m, like
  // set_goal(meter_t).
  units::meter_t travel() const;
  // travel_per_rot_m, or nullopt when it is not configured.
  std::optional<double> travel_per_rot_m() const { return travel_per_rot_m_; }
  units::turns_per_second_t velocity() const {
    return units::turns_per_second_t{velocity_rps_};
  }
  double velocity_rps() const { return velocity_rps_; }
  // The goal commanded this tick after wrap and soft limits; 0 when not
  // driving a goal (stopped, homing, faulted).
  double goal_rot() const { return goal_rot_; }
  // The gravity feedforward added this tick (0 when not driving a goal).
  double gravity_v() const { return gravity_ff_v_; }
  double tolerance_rot() const { return tolerance_rot_.value(); }

  // For /<sub>/state: position, velocity, goal_rot(), enabled = driving(),
  // at_goal(), connected().
  control::PositionState state() const;

 private:
  enum class Request : std::uint8_t { kStop, kGoal, kHold };

  static constexpr double kInfiniteRot =
      std::numeric_limits<double>::infinity();
  // |homing_v| is at most this fraction of the motor's max_voltage.
  static constexpr double kMaxHomingFraction = 0.5;

  void request(Request kind, double position_rot, double feedforward_v);
  double require_travel_per_rot_m() const;
  void reset_fault();
  bool home(Time now);
  void settle(Time now);
  void reset_homing_run();
  void fault(PositionFault reason);
  void idle(PositionPhase phase);
  void drive_goal(Request request, double request_rot, double request_ff_v,
                  Time now);
  double wrap(double goal) const;
  double gravity_at(double position_rot) const;
  bool drives_home() const {
    return homing_ == Homing::kLimitSwitch || homing_ == Homing::kStall;
  }

  Node* node_;
  const HardwareLink* link_{nullptr};
  std::string label_;  // "PositionMechanism '<name>'", for errors
  Motor motor_;
  DriverStation ds_;
  std::optional<DigitalInput> limit_switch_;
  std::optional<CANcoder> absolute_;

  // Parameters.
  TunableDouble tolerance_rot_;
  Duration at_goal_debounce_{};
  double min_rot_{0}, max_rot_{0};
  double units_per_rot_{1};
  std::optional<double> travel_per_rot_m_;
  double wrap_rot_{0};
  Gravity gravity_{Gravity::kElevator};
  double gravity_v_{0};
  double gravity_zero_rot_{0};
  bool motion_magic_{true};
  int slot_{0};
  Homing homing_{Homing::kNone};
  double homing_v_{0};
  double home_rot_{0};
  Duration homing_timeout_{};
  double homing_stall_rps_{0};
  Duration homing_stall_time_{};
  double homing_stall_current_a_{0};
  Duration homing_min_push_{};
  double homing_min_travel_rot_{0};
  Duration gap_{};                  // ObservationGap: a stalled node past it
  double max_velocity_rps_{0};      // the motor's, for frame-jump detection
  Duration rezero_skew_{};          // RezeroAgeBound: homing sample ages
  Duration readiness_age_bound_{};  // ReadinessAgeBound: at_goal sample+link
  Duration frame_jump_slack_{};  // 1 status/gateway period for CAN/UDP jitter
  bool switch_closed_reads_{false};
  int home_samples_{1};
  double home_margin_rot_{0};
  double absolute_rot_per_sensor_rot_{1};
  double absolute_offset_rot_{0};
  double absolute_margin_rot_{0};
  double stall_velocity_rps_{0};
  double stall_current_a_{0};
  Duration stall_time_{};
  Duration move_timeout_{};

  // This tick's request.
  Request request_{Request::kStop};
  double request_rot_{0};
  double request_ff_v_{0};
  std::uint64_t request_tick_{0};  // node.tick() of the update() it came from
  ForgottenUpdateCheck forgotten_update_;

  // State.
  PositionPhase phase_{PositionPhase::kUnhomed};
  PositionFault fault_{PositionFault::kNone};
  bool driving_{false};
  bool connected_{false};
  double position_rot_{0};
  double velocity_rps_{0};
  double goal_rot_{0};
  double gravity_ff_v_{0};
  int home_count_{0};  // consecutive closed switch readings while unzeroed
  std::optional<Time> homing_since_;  // first push since a zero or disable
  std::optional<Time> push_since_;    // start of the current, unbroken push
  std::uint64_t push_interruptions_{0};
  double push_start_rot_{0};  // position where that push began
  double push_last_rot_{0};   // position at the last push tick
  Time push_last_at_{};
  std::optional<Duration> push_last_age_;
  Debounce homing_still_debounce_;
  // A limit switch has set the frame and the mechanism has not yet come to
  // rest: home_samples consecutive valid samples below homing_stall_rps.
  bool settling_{false};
  int rest_count_{0};  // consecutive such samples, at most home_samples
  // Node-clock acquisition time of the last distinct recent velocity sample,
  // so a sample read on several ticks counts once.
  std::optional<Time> rest_sample_at_;
  std::optional<double> held_rot_;
  std::uint64_t held_interruptions_{0};
  std::optional<double> goal_anchor_rot_;  // move timer restarts past it
  Time goal_since_{};
  Debounce at_goal_debounce_state_;
  Debounce stall_debounce_;
};

}  // namespace talos::mechanisms
