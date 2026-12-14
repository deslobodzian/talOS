#pragma once

// talOS node_api: C ABI over talos::Node, devices and the test harness for
// non-C++ nodes (talOS/python). Each entry wraps one C++ operation 1:1; only
// the schema-driven struct codec (talos._messages) lives on the far side
// (REQ-CONTRACT-15).
//   libtalos_node.so          node + devices + talos_run
//   libtalos_node_testing.so  above + Sim / SimHardware (testonly)
// Rules:
//   - talos_abi_version() changes whenever the exported surface changes.
//   - No exception crosses this boundary: errors return TALOS_ERR/NULL/-1 with
//     talos_last_error() set.
//   - A callback returns 0 on success; nonzero throws on the C++ side back to
//     the caller (talos_sim_* or talos_run).
//   - Durations and times are integer nanoseconds.

#include "talOS/node_api/node_api_core.h"
#include "talOS/node_api/node_api_devices.h"
#include "talOS/node_api/node_api_mechanisms.h"
#include "talOS/node_api/node_api_testing.h"
