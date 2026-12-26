#pragma once

// Physics-backed simulation backend for software tests (GradleRIO excludes
// sim_* headers; see build.gradle). Explicit sim clock, deterministic stepping,
// TalonFX/TalonFXS P+FF + TorqueCurrentFOC + Motion Magic/Expo emulation.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "config_error.h"
#include "gateway.h"
#include "sim_backend.h"
#include "sim_models.h"
#include "sim_noise.h"
#include "sim_plant.h"
#include "sim_world_state.h"

namespace talos::hardware::sim {

// Physics-backed Backend. Implemented out-of-line across sim_physics*.cc.
class PhysicsSimBackend final : public SimBackendBase {
 public:
  using WorldInput = sim::WorldInput;
  using WorldRange = sim::WorldRange;

  // The plant's clock against the Reads' sample times. Each Read adds its
  // interval to a signed remainder and steps the plant the nearest whole
  // number of steps, at most max_steps; time beyond that cap is dropped
  // (counted, never caught up). Without a plant, each Read steps up to
  // kMaxReadStepUs and drops the rest, lag_us stays 0, and max_steps 0.
  static constexpr uint64_t kMaxReadStepUs = 50000;
  struct PlantTime {
    uint64_t stepped_us{}, dropped_us{}, dropped_ticks{};
    int32_t lag_us{};  // in [-step_us/2, step_us/2); ages are max(lag_us, 0)
    uint32_t max_steps{};  // 2 * ceil(period_us / step_us)
  };

  explicit PhysicsSimBackend(PhysicsOptions options = {});

  const WorldState& truth() const { return truth_; }

  // Local motor types applied on every later Configure (motor_type is off the
  // wire). Unknown motors keep their configured type (Kraken X60 off wire).
  void SetLocalMotorTypes(const Config& local);
  // Home switches, swerve modules, hard stops, battery/noise/chassis/mechanism
  // specs, and world inputs: all survive every later Configure().
  void SetHomeSwitches(std::vector<HomeSwitch> switches);
  void SetSwerveModules(std::vector<SwerveModuleSpec> modules);
  void SetHardStops(std::vector<HardStop> stops);
  void SetBatteryModel(const BatteryModel& model);
  void ClearSupplyVoltageOverride();
  void SetNoiseModel(const NoiseModel& model);
  const NoiseModel& noise_model() const { return noise_model_; }
  void SetChassisDynamics(const ChassisDynamics& dynamics);
  void SetMechanisms(std::vector<MechanismSpec> specs);

  bool GetDigitalOutput(uint16_t id) const;
  PwmRequest GetPwm(uint16_t id) const;
  LedRequest GetLed(uint16_t id) const;

  // Backend interface. With a plant attached, Configure also binds it and
  // refuses incompatible chains, specs, step_us, duplicate world inputs, or a
  // failed plant (reported in last_config_error()).
  bool Configure(const Config& config) override;
  bool Apply(std::span<const MotorRequest> commands) override;
  bool Read(State& state) override;
  bool PositionsArePhysical() const override { return restart_reads_ == 0; }
  void Neutral() override;
  bool ApplyMotorTuning(const MotorTuningRequest& request,
                        MotorTuningAck& out_ack) override;

  // Deterministic stepping without a Gateway: advances models by dt_s under
  // the currently applied commands (or AdvancePlantTime with a plant).
  void Step(double dt_s);

  // Controlled inputs and faults.
  void SetDigitalInput(uint16_t id, bool value);
  void SetForwardLimitPressed(uint16_t motor_id, bool pressed);
  void SetReverseLimitPressed(uint16_t motor_id, bool pressed);
  void SetAnalogInput(uint16_t id, double voltage);
  void SetEncoder(uint16_t id, double position_rot, double velocity_rps);
  void SimulateDeviceReset(uint16_t id) override;
  void BeginRestoreAfterReset(std::span<const uint16_t> ids) override;
  void FreezeFeedback(uint16_t motor_id);
  void UnfreezeFeedback(uint16_t motor_id);
  void SetMotorConnected(uint16_t motor_id, bool connected);
  void SetSensorConnected(uint16_t sensor_id, bool connected);
  void SetLedConnected(uint16_t led_id, bool connected);
  void SetCanRange(uint16_t sensor_id, double distance_m, bool detected,
                   double signal_strength = 5000.0, double std_dev_m = 0.0);
  void SetSupplyVoltage(double volts);
  double supply_voltage() const { return supply_v_; }
  void SetPowerHealth(double battery_v, bool brownout);
  void RestartController();
  // Teleports the simulated chassis (external plant or analytic) to
  // (x_m, y_m, yaw_rad) with zero velocity (sim-only staging, REQ-DEV-05).
  bool TeleportChassis(double x_m, double y_m, double yaw_rad);
  // The same, putting the plant's world back too (ExternalPlant::RestartMatch).
  bool RestartMatch(double x_m, double y_m, double yaw_rad);
  // Explicit reported-gyro overrides (rot/s); does not move physical truth_.
  void SetChassisYawRate(double yaw_rate_rps);
  void SetGyro(double yaw_rot, double yaw_rate_rps);
  void SetGyroAttitude(double pitch_rot, double roll_rot);
  // Override inferred placement, or register arbitrarily named module pairs.
  void SetSwerveModuleGeometry(uint16_t drive_id, uint16_t steer_id, double x_m,
                               double y_m);

  double chassis_yaw_rot() const { return yaw_rot_; }
  double applied_voltage(std::size_t motor_index) const;

  // Motors Configure hands ExternalPlant::Bind for `config`, in config order.
  // The returned string_views alias `config`, which must outlive them.
  [[nodiscard]] static std::vector<PlantMotor> PlantMotors(
      const Config& config);
  static std::vector<PlantMotor> PlantMotors(const Config&& config) = delete;

  // Non-owning external plant bound at the next Configure; nullptr detaches.
  void SetPlant(ExternalPlant* plant);
  void SetWorldInputs(std::vector<WorldInput> inputs);
  // CANranges that measure through the plant's rangefinders; each overrides
  // SetCanRange for its sensor. Bound at the next Configure.
  void SetWorldRanges(std::vector<WorldRange> ranges);
  const PlantTime& plant_time() const { return plant_time_; }
  std::optional<ConfigError> last_config_error() const override {
    return config_error_;
  }

 private:
  bool MoveChassis(double x_m, double y_m, double yaw_rad, bool restart_match);
  struct Profile {
    double profile_pos_rot{};
    double profile_vel_rps{};
    bool active{};
  };
  struct CanFrameSchedule {
    bool initialized{false};
    uint64_t sample_time_us{0};
    uint64_t nominal_next_us{0};
    uint64_t next_arrival_us{0};
  };
  struct Module {
    std::size_t drive;
    std::size_t steer;
    double x_m;
    double y_m;
    double previous_surface_speed_mps{};
  };
  struct ManualEncoder {
    double position_rot{};
    double velocity_rps{};
  };
  struct SimCanRange {
    double distance_m{};
    bool detected{};
    double signal_strength{};
    double std_dev_m{};
  };
  struct SensorReading {
    double position_rot{};
    double velocity_rps{};
  };
  struct PlantCurrent {
    double amperes;
    double volts;
  };
  struct BoundHomeSwitch {
    std::size_t input;
    std::size_t motor;
    double closed_at_rot;
    bool closed_above;
    bool closed_reads;
  };
  struct BoundHardStop {
    std::optional<double> min_rot;
    std::optional<double> max_rot;
  };
  struct BoundMechanism {
    bool active{false};
    double inertia_kg_m2{0.0};
    LoadKind load{LoadKind::kRoller};
    double viscous_damping_nm_per_radps{0.0};
    double static_friction_nm{0.0};
  };
  // plant_input: its index in the last Bind's inputs, after the world inputs.
  struct BoundWorldRange {
    std::size_t sensor;
    std::size_t plant_input;
  };
  struct BoundWorldInput {
    std::size_t input;
    bool closed_reads;
    bool closed;
  };

  // Configuration bindings and device indexing (sim_physics.cc).
  void ConfigureSwerve();
  void BindHomeSwitches();
  void BindHardStops();
  void BindMechanisms();
  int MotorIndex(uint16_t id) const;
  int MotorIndexByName(std::string_view name) const;
  std::pair<std::size_t, double> ResolveRootMaster(std::size_t i) const;
  static double RotorToSensorOf(const MotorConfig& m);
  static double SensorToMechanismOf(const MotorConfig& m);
  static double GearOf(const MotorConfig& m);
  double RotorToSensor(std::size_t i) const;
  double SensorToMechanism(std::size_t i) const;
  double Gear(std::size_t i) const;

  // Feedback frames, limit gating, and CAN jitter (sim_physics_feedback.cc).
  double OutputDirection(std::size_t i) const;
  double Direction(std::size_t i) const;
  double FeedbackDirection(std::size_t i) const;
  double FeedbackOffset(std::size_t i) const;
  bool ReadsOwnAxis(std::size_t i) const;
  SensorReading CANcoderReading(std::size_t sensor) const;
  double MechPosition(std::size_t i) const;
  double FramePosition(std::size_t i) const;
  double MechVelocity(std::size_t i) const;
  bool FeedbackValid(std::size_t i) const;
  bool SoftLimitBlocks(std::size_t i, double volts) const;
  bool ReadingSoftLimitBlocks(std::size_t i, double root_volts) const;
  bool EnforceHardStop(std::size_t i);
  bool LimitSwitchBlocks(std::size_t i, double volts) const;
  uint64_t CanStatusPeriodUs() const;
  void ResetNoiseState();
  bool AdvanceCanSchedule(CanFrameSchedule& sched, SplitMix64& rng,
                          uint64_t now_us) const;
  MotorSample HeldSample(std::size_t i, uint64_t now_us,
                         uint32_t extra_age_us = 0) const;
  uint32_t HardLimitFlags(std::size_t i) const;

  // External plant binding, clock, and drive law (sim_physics_plant.cc).
  uint32_t PlantMaxSteps() const;
  bool BindPlant();
  bool RefusePlant(ConfigError error);
  ConfigError MotorRefusal(std::size_t i, std::string message) const;
  std::optional<ConfigError> PlantRefusal() const;
  void SyncFromPlant();
  void UpdateWorldRanges();
  void AdvancePlantTime(uint64_t delta_us);
  bool StepPlant(int steps, const std::array<double, kMaxMotors>& raw_volts);
  PlantCurrent PlantCurrentAt(std::size_t i, const PlantDrive& d, double rps,
                              double supply_v) const;
  static double PlantSupplyCurrent(const MotorConfig& m,
                                   const PlantCurrent& carried,
                                   double supply_v);
  PlantDrive DriveFor(std::size_t i, const std::array<double, kMaxMotors>& raw,
                      const std::array<bool, kMaxMotors>& powered,
                      double supply_v) const;

  // Battery bus equilibrium, brownout, and electrical limits
  // (sim_physics_battery.cc).
  void ApplyRestingBattery();
  void UpdateBrownout();
  bool OutputsNeutralizedByBrownout() const;
  static double PeakTorqueCurrent(const MotorConfig& m);
  double LimitWindingVoltageAt(std::size_t i, const MotorConfig& m,
                               double volts, double supply_v,
                               double rotor_velocity_rps,
                               bool* supply_limited = nullptr) const;
  double LimitWindingVoltage(std::size_t i, const MotorConfig& m,
                             double volts) const;
  double SignedStatorCurrentAt(std::size_t i, const MotorConfig& m,
                               double applied_v, bool powered,
                               double rotor_velocity_rps) const;
  double SignedStatorCurrent(std::size_t i, const MotorConfig& m) const;
  double StatorCurrent(std::size_t i, const MotorConfig& m) const;
  double SupplyCurrentAt(std::size_t i, const MotorConfig& m, double applied_v,
                         bool powered, double supply_v,
                         double rotor_velocity_rps) const;
  double SupplyCurrent(std::size_t i, const MotorConfig& m) const;
  double TorqueCurrentVoltsAt(std::size_t i, const MotorConfig& m,
                              double amperes, double supply_v,
                              double rotor_velocity_rps) const;
  double TorqueCurrentVolts(std::size_t i, const MotorConfig& m,
                            double amperes) const;
  double ResolveCommandsAtSupply(
      double supply_v, const std::array<double, kMaxMotors>& profile_accel,
      const std::array<bool, kMaxMotors>& profiled,
      std::array<bool, kMaxMotors>& powered_out,
      std::array<double, kMaxMotors>& raw_volts_out,
      std::array<double, kMaxMotors>& applied_volts_out) const;
  void SolveSupplyAndResolveCommands(
      const std::array<double, kMaxMotors>& profile_accel,
      const std::array<bool, kMaxMotors>& profiled,
      std::array<double, kMaxMotors>& raw_volts_out);

  // Profiles, command resolution, and tick orchestration (sim_physics_step.cc).
  static double AdvanceProfile(Profile& p, const MotorConfig& cfg, double goal,
                               double dt);
  static double AdvanceExpoProfile(Profile& p, const MotorConfig& cfg,
                                   double goal, double dt);
  std::optional<double> TorqueCurrentDemandA(std::size_t i, bool profiled,
                                             double profile_accel) const;
  void StepModels(double dt_s, int plant_steps = 0);

  // Rigid-body shaft and swerve chassis integrators (sim_physics_dynamics.cc).
  bool DynamicChassisActive() const;
  void StepRigidBodyShaft(std::size_t root,
                          const std::array<double, kMaxMotors>& raw_volts,
                          double dt_s, std::array<bool, kMaxMotors>& stepped);
  void StepChassisDynamic(const std::array<double, kMaxMotors>& raw_volts,
                          double dt_s);
  void StepChassis(double dt_s);

  Config config_;
  std::size_t can_bus_count_{};
  PhysicsOptions options_;
  WorldState truth_;
  double gyro_zero_yaw_rad_{};
  double elapsed_s_{};
  std::optional<uint64_t> previous_time_;
  std::array<AxisState, kMaxMotors> axes_{};
  std::array<double, kMaxMotors> frame_origin_rot_{};
  std::array<Profile, kMaxMotors> profiles_{};
  std::vector<Module> modules_;
  int restart_reads_{0};  // 2 at a RestartMatch; the next Read's jump is its
  bool gyro_override_{false};
  bool gyro_attitude_override_{false};
  bool brownout_{false};
  std::array<double, kMaxMotors> applied_volts_{};
  std::array<double, kMaxMotors> torque_demand_a_{};
  std::array<bool, kMaxMotors> powered_{};
  std::array<bool, kMaxMotors> frozen_{};
  std::array<MotorSample, kMaxMotors> held_{};
  std::array<uint64_t, kMaxMotors> held_at_us_{};
  std::array<bool, kMaxMotors> motor_connected_{};
  std::array<bool, kMaxMotors> forward_pressed_{};
  std::array<bool, kMaxMotors> reverse_pressed_{};
  std::array<bool, kMaxSensors> sensor_connected_{};
  std::array<uint64_t, kMaxSensors> sensor_read_at_us_{};
  std::array<bool, kMaxLeds> led_connected_{};
  std::array<int, kMaxMotors> motor_to_sensor_;
  std::array<int, kMaxSensors> sensor_driver_;
  std::unordered_map<uint16_t, bool> digital_inputs_{};
  std::unordered_map<uint16_t, double> analog_inputs_{};
  std::unordered_map<uint16_t, ManualEncoder> encoders_{};
  std::unordered_map<uint16_t, SimCanRange> canranges_{};
  std::unordered_map<std::string, MotorType> local_motor_types_{};
  std::vector<HomeSwitch> home_switches_;
  std::vector<BoundHomeSwitch> bound_home_switches_;
  std::vector<HardStop> hard_stops_;
  std::array<BoundHardStop, kMaxMotors> bound_hard_stops_{};
  std::vector<MechanismSpec> mechanisms_;
  std::array<BoundMechanism, kMaxMotors> bound_mechanisms_{};
  BatteryModel battery_model_{};
  std::optional<double> supply_voltage_override_;
  bool explicit_brownout_{false};
  bool brownout_latched_{false};
  bool brownout_neutral_tick_{false};
  NoiseModel noise_model_{};
  SplitMix64 gyro_rng_{};
  double gyro_bias_radps_{0.0};
  double gyro_bias_integrated_rad_{0.0};
  double gyro_rate_noise_sample_radps_{0.0};
  double gyro_noise_integrated_rad_{0.0};
  std::array<SplitMix64, kMaxMotors> motor_rng_{};
  std::array<SplitMix64, kMaxSensors> sensor_rng_{};
  std::array<SplitMix64, kMaxEncoders> encoder_rng_{};
  std::array<CanFrameSchedule, kMaxMotors> motor_can_schedule_{};
  std::array<CanFrameSchedule, kMaxSensors> sensor_can_schedule_{};
  std::array<SensorSample, kMaxSensors> held_sensor_{};
  ChassisDynamics chassis_dynamics_{};
  double chassis_vx_body_mps_{0.0};
  double chassis_vy_body_mps_{0.0};
  double chassis_omega_radps_{0.0};
  double chassis_ax_body_mps2_{0.0};
  double chassis_ay_body_mps2_{0.0};
  std::vector<SwerveModuleSpec> configured_modules_;
  double supply_v_{kSimRestingSupplyV};
  double yaw_rot_{0.0};
  double yaw_rate_rps_{0.0};
  double pitch_rot_{0.0};
  double roll_rot_{0.0};
  ExternalPlant* plant_{nullptr};
  bool plant_bound_{false};
  bool plant_failed_{false};
  std::string plant_failure_;
  PlantTime plant_time_{};
  int64_t plant_acc_us_{0};
  std::array<bool, kMaxMotors> owned_{};
  std::array<PlantDrive, kMaxMotors> drives_{};
  std::array<double, kMaxMotors> plant_amperes_{};
  std::vector<WorldInput> world_inputs_;
  std::vector<BoundWorldInput> bound_world_inputs_;
  std::vector<WorldRange> world_ranges_;
  std::vector<BoundWorldRange> bound_world_ranges_;
  std::optional<ConfigError> config_error_;
};

}  // namespace talos::hardware::sim
