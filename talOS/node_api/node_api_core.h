#pragma once

// Core node runtime, parameters, pub/sub, and state machine C ABI declarations
// (included by talOS/node_api/node_api.h).

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TALOS_NODE_ABI_VERSION 48u

enum {
  TALOS_OK = 0,
  TALOS_ERR = -1,
};

typedef struct TalosNode TalosNode;  // a talos::Node
typedef struct TalosSim TalosSim;    // a talos::testing::Sim
typedef struct TalosSimHardware TalosSimHardware;

typedef int32_t (*TalosCallback)(void* user);
typedef int32_t (*TalosMessageCallback)(const void* data, uint32_t size,
                                        void* user);
// Builds the user's object on `node` (subscribing, publishing, taking
// handles, calling talos_node_set_update).
typedef int32_t (*TalosFactory)(TalosNode* node, void* user);

// A message type's schema identity (talOS/schema/identity.h): Python's
// <Struct>.TALOS_SCHEMA_NAME, TALOS_SCHEMA_HASH and TALOS_SCHEMA_BFBS, as
// C++'s talos::Descriptor<M>. The bytes are copied during the call.
typedef struct TalosSchema {
  const char* name;
  uint64_t hash;
  const void* bfbs;
  uint32_t bfbs_size;
} TalosSchema;

uint32_t talos_abi_version(void);
// Last error on this thread: set on failure, cleared on success. Never NULL.
const char* talos_last_error(void);

// --- running a node ------------------------------------------------------

// talos::Run for a node built by `factory`: flags (--sim --describe --log
// --session-id --config --replay --duration-s), describe, replay, logging.
// Returns the process exit code.
int32_t talos_run(int32_t argc, char** argv, const char* node_name,
                  const char* node_target, TalosFactory factory, void* user);

// --- node ----------------------------------------------------------------

const char* talos_node_name(const TalosNode* node);
int32_t talos_node_simulation(const TalosNode* node);
// 1 while the node is built to answer --describe (Node::describing()).
int32_t talos_node_describing(const TalosNode* node);
int64_t talos_node_now_ns(const TalosNode* node);
uint64_t talos_node_tick(const TalosNode* node);
// The update() index state machines stamp a transition with.
uint64_t talos_node_next_update(const TalosNode* node);
int64_t talos_node_period_ns(const TalosNode* node);
int64_t talos_node_command_timeout_ns(const TalosNode* node);
// Optional [field] dimensions in metres: returns 1 with non-NULL outputs set
// when configured, 0 when unset, TALOS_ERR on error.
int32_t talos_node_field(const TalosNode* node, double* out_length_m,
                         double* out_width_m);
const char* talos_node_config_path(const TalosNode* node);
// Session output directory (parent of --log), or NULL when absent. Valid until
// the next call on this thread.
const char* talos_node_session_dir(const TalosNode* node);
// Copies this subsystem's [trajectories] entry `name` as an absolute path into
// `out` (NUL-terminated). TALOS_ERR if undeclared or `out_size` is too small.
int32_t talos_node_trajectory_path(const TalosNode* node, const char* name,
                                   char* out, uint32_t out_size);

// Parameter kinds. ANY takes the key's own type; LIST takes an array of
// either element kind (an empty array reports DOUBLE_LIST).
enum {
  TALOS_PARAM_ANY = 0,
  TALOS_PARAM_BOOL = 1,
  TALOS_PARAM_INT = 2,
  TALOS_PARAM_DOUBLE = 3,
  TALOS_PARAM_STRING = 4,
  TALOS_PARAM_STRING_LIST = 5,
  TALOS_PARAM_DOUBLE_LIST = 6,
  TALOS_PARAM_LIST = 7,
};
// The pointers are valid until the next talos_node_param call on this thread.
typedef struct TalosParam {
  int32_t kind;  // what was found
  int32_t boolean;
  int64_t integer;
  double number;
  const char* string;
  uint64_t count;              // elements of a list kind
  const double* numbers;       // DOUBLE_LIST: `count` values
  const char* const* strings;  // STRING_LIST: `count` strings
} TalosParam;
// Parameter key from this subsystem's table (1 found, 0 optional missing,
// TALOS_ERR if required missing or wrong type).
int32_t talos_node_param(const TalosNode* node, const char* key, int32_t kind,
                         int32_t required, TalosParam* out);
// Same on another subsystem's table (factory only; missing subsystem errors).
int32_t talos_node_param_of(const TalosNode* node, const char* subsystem,
                            const char* key, int32_t kind, int32_t required,
                            TalosParam* out);

// Registration (factory only; returns index >= 0 or -1). Without on_message:
// keeps newest; with on_message: up to 64/drain, woken per `wake`
// (talos::Wake).
enum {  // talos::Wake
  TALOS_WAKE_ON_PUBLISH = 0,
  TALOS_WAKE_AT_DRAIN = 1,
};
int64_t talos_node_subscribe(TalosNode* node, const char* topic,
                             uint32_t message_bytes, const TalosSchema* schema,
                             int32_t optional, int32_t wake,
                             TalosMessageCallback on_message, void* user);
int64_t talos_node_publish(TalosNode* node, const char* topic,
                           uint32_t message_bytes, const TalosSchema* schema);
int64_t talos_node_publish_bytes(TalosNode* node, const char* topic,
                                 uint32_t max_bytes, uint32_t slots,
                                 int32_t drop_newest, int32_t external);
int32_t talos_node_every(TalosNode* node, int64_t period_ns, TalosCallback fn,
                         void* user);
// The update() the framework calls every period. --describe then reports the
// node's update as one through the C ABI ("abi_update"), which the launcher
// holds to its Python actuator period rule.
int32_t talos_node_set_update(TalosNode* node, TalosCallback fn, void* user);

// Subscription `index`: the latest message (zeros until the first), ...
const void* talos_subscription_value(const TalosNode* node, int64_t index);
int32_t talos_subscription_has_value(const TalosNode* node, int64_t index);
// Consumer now minus writer publication time, in ns; INT64_MAX before the
// first.
int64_t talos_subscription_age_ns(const TalosNode* node, int64_t index);
// max_age_ns < 0: [robot] command_timeout_us.
int32_t talos_subscription_fresh(const TalosNode* node, int64_t index,
                                 int64_t max_age_ns);
int32_t talos_subscription_updated(const TalosNode* node, int64_t index);
// Returns 1 sent, 0 dropped by the transport, TALOS_ERR.
int32_t talos_publisher_send(TalosNode* node, int64_t index, const void* data,
                             uint32_t size);
// Returns 1 sent, 0 dropped or longer than max_bytes, TALOS_ERR.
int32_t talos_byte_publisher_send(TalosNode* node, int64_t index,
                                  const void* data, uint32_t size);

// StateMachine `index`, created with an integer initial state.
int64_t talos_state_machine_create(TalosNode* node, int64_t initial);
int64_t talos_state_machine_state(const TalosNode* node, int64_t index);
int64_t talos_state_machine_previous(const TalosNode* node, int64_t index);
int32_t talos_state_machine_go(TalosNode* node, int64_t index, int64_t next);
int64_t talos_state_machine_time_in_state_ns(const TalosNode* node,
                                             int64_t index);
int32_t talos_state_machine_just_entered(const TalosNode* node, int64_t index);

#ifdef __cplusplus
}  // extern "C"
#endif
