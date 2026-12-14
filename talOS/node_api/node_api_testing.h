#pragma once

// Sim and SimHardware test-harness C ABI declarations
// (libtalos_node_testing.so only; included by talOS/node_api/node_api.h).

#include "talOS/node_api/node_api_devices.h"

#ifdef __cplusplus
extern "C" {
#endif

// --- test harness (libtalos_node_testing.so only) ------------------------

TalosSim* talos_sim_create(const char* config_path);
TalosSim* talos_sim_from_toml(const char* robot_toml);
void talos_sim_destroy(TalosSim* sim);
// Sets the session output directory the nodes this Sim hosts report through
// talos_node_session_dir. `path` NULL or "" clears it. Call before
// talos_sim_add.
int32_t talos_sim_set_session_dir(TalosSim* sim, const char* path);
// Builds a node named `node_name` with `factory`, before or after stepping.
// NULL on error.
TalosNode* talos_sim_add(TalosSim* sim, const char* node_name,
                         TalosFactory factory, void* user);
// Stops and removes the hosted node named `node_name`, destroying it so the
// name may be added again later. Fails if absent or called inside step.
int32_t talos_sim_remove(TalosSim* sim, const char* node_name);
TalosNode* talos_sim_node(TalosSim* sim, const char* node_name);
int32_t talos_sim_step(TalosSim* sim, int64_t duration_ns);
// Pauses only this node for duration_ns; resume ends a pause early.
int32_t talos_sim_pause(TalosSim* sim, const char* node_name,
                        int64_t duration_ns);
int32_t talos_sim_resume(TalosSim* sim, const char* node_name);
int64_t talos_sim_now_ns(const TalosSim* sim);
int32_t talos_sim_publish_raw(TalosSim* sim, const char* topic,
                              const void* data, uint32_t size);
// Copies the newest message on `topic` into `out`: 1 copied, 0 none yet.
int32_t talos_sim_latest_raw(const TalosSim* sim, const char* topic, void* out,
                             uint32_t size);
// Queries or copies the newest byte message on `topic`: sets *out_size to its
// length (0 when none), copies into `out` when non-NULL (error if capacity is
// smaller), and returns 1 when present, 0 when none yet, TALOS_ERR on error.
int32_t talos_sim_latest_bytes(const TalosSim* sim, const char* topic,
                               void* out, uint32_t capacity,
                               uint32_t* out_size);
// The Driver Station mode generation a producer that drained the newest
// packet on /hw/state/driver_station stamps: its mode_since_us when its flags
// name a mode, 0 otherwise or before any packet.
uint64_t talos_sim_driver_station_generation(const TalosSim* sim);
// Publishes a TargetEnvelope around `message` (`size` bytes aligned to
// `alignment`) on /<subsystem>/target/<source>: active = 1, or, with
// `message` NULL, a release (active = 0). Stamped with `*mode_since_us`, or,
// with `mode_since_us` NULL, talos_sim_driver_station_generation.
int32_t talos_sim_publish_target(TalosSim* sim, const char* subsystem,
                                 const char* source, const void* message,
                                 uint32_t size, uint32_t alignment,
                                 const uint64_t* mode_since_us);
// The newest envelope on that lane: 1 and its message copied into `out`
// (`*active` set) when there is one, 0 when none yet.
int32_t talos_sim_latest_target(const TalosSim* sim, const char* subsystem,
                                const char* source, void* out, uint32_t size,
                                uint32_t alignment, int32_t* active);

TalosSimHardware* talos_sim_hardware_create(TalosSim* sim);
void talos_sim_hardware_destroy(TalosSimHardware* hw);
int32_t talos_sim_hardware_enable(TalosSimHardware* hw, int32_t on);
int32_t talos_sim_hardware_ideal_motors(TalosSimHardware* hw, int32_t on);
// Feedback for (node, device), by the names the node uses.
int32_t talos_sim_hardware_set_motor(
    TalosSimHardware* hw, const char* node, const char* device, double position,
    double velocity, uint32_t position_age_us, uint32_t velocity_age_us,
    double temperature_c, double supply_current_a, double stator_current_a);
// SimHardware::set_limit_switches: the motor's forward and reverse TalonFX
// limit switches, asserted (nonzero) or not, from the next state on.
int32_t talos_sim_hardware_set_limit_switches(TalosSimHardware* hw,
                                              const char* node,
                                              const char* device,
                                              int32_t forward, int32_t reverse);
int32_t talos_sim_hardware_set_digital_input(TalosSimHardware* hw,
                                             const char* node,
                                             const char* device, int32_t value);
int32_t talos_sim_hardware_set_analog_input(TalosSimHardware* hw,
                                            const char* node,
                                            const char* device, double volts);
int32_t talos_sim_hardware_set_encoder(TalosSimHardware* hw, const char* node,
                                       const char* device, double position,
                                       double velocity);
int32_t talos_sim_hardware_set_cancoder(TalosSimHardware* hw, const char* node,
                                        const char* device, double position,
                                        double velocity,
                                        uint32_t position_age_us,
                                        uint32_t velocity_age_us);
int32_t talos_sim_hardware_set_gyro(TalosSimHardware* hw, const char* node,
                                    const char* device, double yaw,
                                    double yaw_rate, uint32_t yaw_age_us,
                                    uint32_t yaw_rate_age_us);
int32_t talos_sim_hardware_set_gyro_attitude(TalosSimHardware* hw,
                                             const char* node,
                                             const char* device,
                                             double pitch_rot, double roll_rot);
int32_t talos_sim_hardware_set_canrange(TalosSimHardware* hw, const char* node,
                                        const char* device, double distance_m,
                                        int32_t detected,
                                        double signal_strength,
                                        double std_dev_m);
// SimHardware::set_gateway_clock: the gateway clock reads sim time +
// gateway_offset_ns, and each state, and the Driver Station packet sent with
// it, is sampled latency_ns before it goes out.
int32_t talos_sim_hardware_set_gateway_clock(TalosSimHardware* hw,
                                             int64_t gateway_offset_ns,
                                             int64_t latency_ns);
// Marks every device of `node` named `device` (dis)connected.
int32_t talos_sim_hardware_set_connected(TalosSimHardware* hw, const char* node,
                                         const char* device, int32_t connected);
// SimHardware::reset_device: the next state counts a reset of the device, and
// it and the state after mask it with what the gateway masks along with it.
int32_t talos_sim_hardware_reset_device(TalosSimHardware* hw, const char* node,
                                        const char* device);
// SimHardware::lose_states: the next `count` gateway ticks publish nothing.
int32_t talos_sim_hardware_lose_states(TalosSimHardware* hw, int32_t count);
// SimHardware::reboot: a new gateway boot id from the next state on.
int32_t talos_sim_hardware_reboot(TalosSimHardware* hw);
// The Driver Station packet to forward from now on
// (SimHardware::set_driver_station); the rest of the packet is zero. NULL
// stops forwarding: the Driver Station goes silent
// (SimHardware::stop_driver_station).
typedef struct TalosDriverStationPacket {
  uint32_t flags;    // TALOS_DS_*
  int32_t alliance;  // talos::driver_station::Alliance
  int32_t station;
  float match_time_s;
  TalosJoystick joysticks[TALOS_DS_MAX_JOYSTICKS];
  int32_t match_type;     // TALOS_MATCH_TYPE_*
  int32_t match_number;   // 0..65535
  int32_t replay_number;  // 0..255
  char game_specific_message[TALOS_DS_GAME_MESSAGE_LENGTH];
  char event_name[TALOS_DS_EVENT_NAME_LENGTH];
} TalosDriverStationPacket;
int32_t talos_sim_hardware_set_driver_station(
    TalosSimHardware* hw, const TalosDriverStationPacket* packet);
// Raw requests: last value explicitly requested, unchanged by expiry,
// omission from a later request, or disable.
typedef struct TalosMotorRequest {
  int32_t mode;  // TALOS_MODE_*
  int32_t slot;
  double demand;
  double ff_volts;
} TalosMotorRequest;
int32_t talos_sim_hardware_motor_request(const TalosSimHardware* hw,
                                         const char* node, const char* device,
                                         TalosMotorRequest* out);
// Returns 0/1, or TALOS_ERR.
int32_t talos_sim_hardware_digital_output(const TalosSimHardware* hw,
                                          const char* node, const char* device);
typedef struct TalosLedRequest {
  int32_t mode;  // TALOS_LED_MODE_*
  uint8_t r;
  uint8_t g;
  uint8_t b;
  uint8_t w;
  int32_t start_index;
  int32_t count;
  float rate_hz;
  int32_t brightness;
} TalosLedRequest;
int32_t talos_sim_hardware_pwm(const TalosSimHardware* hw, const char* node,
                               const char* device, double* out);
int32_t talos_sim_hardware_led(const TalosSimHardware* hw, const char* node,
                               const char* device, TalosLedRequest* out);
// Applied outputs after expiry, omission, and enabled gate.
int32_t talos_sim_hardware_applied_motor(const TalosSimHardware* hw,
                                         const char* node, const char* device,
                                         TalosMotorRequest* out);
int32_t talos_sim_hardware_applied_digital_output(const TalosSimHardware* hw,
                                                  const char* node,
                                                  const char* device);
int32_t talos_sim_hardware_applied_pwm(const TalosSimHardware* hw,
                                       const char* node, const char* device,
                                       double* out);
int32_t talos_sim_hardware_applied_led(const TalosSimHardware* hw,
                                       const char* node, const char* device,
                                       TalosLedRequest* out);

#ifdef __cplusplus
}  // extern "C"
#endif
