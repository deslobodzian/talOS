load("@aspect_bazel_lib//lib:copy_to_bin.bzl", "copy_to_bin")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_cc_shared_node", "talos_messages", "talos_py_node")

# The roster's member names, which //tools:new_subsystem_test holds the
# scaffold's refused subsystem names to.
exports_files(
    ["roster.h"],
    visibility = ["//tools:__pkg__"],
)

# One launcher console line composed and handed to its stream in one write.
cc_library(
    name = "console_line",
    hdrs = ["console_line.h"],
)

cc_test(
    name = "console_line_test",
    size = "small",
    srcs = ["console_line_test.cc"],
    deps = [
        ":console_line",
        "@googletest//:gtest_main",
    ],
)

# Session classification and retention facts (session_retention.h): reads
# manifests, .tlog files and the cached verdict without shared memory, locks
# or UDP (REQ-SAFE-35).
cc_library(
    name = "session_retention",
    srcs = ["session_retention.cc"],
    hdrs = ["session_retention.h"],
    visibility = ["//studio/review:__pkg__"],
    deps = [
        ":hardware_record",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:session_manifest",
        "//talOS/hardware:codecs",
        "//talOS/protocol:frame",
    ],
)

# Streaming SHA-256 (FIPS 180-4) of bytes or a file: header-only with zero
# dependencies so both the launcher and Studio's offline tools can share it
# (REQ-SAFE-35).
cc_library(
    name = "file_digest",
    hdrs = ["file_digest.h"],
    visibility = [
        "//studio:__subpackages__",
        "//talOS/launcher:__pkg__",
    ],
)

# A session's records: its manifest, run history, lock, retention facts and
# the atomic writes that keep them.
cc_library(
    name = "session",
    srcs = [
        "session.cc",
        "session_lock.cc",
    ],
    hdrs = [
        "session.h",
        "session_lock.h",
    ],
    implementation_deps = [
        "//talOS/introspection:lock_file",
        "//talOS/memory:shared_memory",
        "@nlohmann_json//:json",
    ],
    visibility = ["//studio/review:__pkg__"],
    deps = [
        ":file_digest",
        ":session_retention",
        "//talOS/events:session_manifest",
        "//talOS/introspection:describe",
        "//talOS/process:realtime_outcome",
        "//talOS/protocol",
    ],
)

# The thread the supervision loop hands its session file jobs to: a restart's
# log trim, a capped log's line, the schedule start file, the lock refresh
# (REQ-OPS-07).
cc_library(
    name = "session_file_worker",
    srcs = ["session_file_worker.cc"],
    hdrs = ["session_file_worker.h"],
    implementation_deps = ["//talOS/process:signals_blocked"],
    deps = ["//talOS/process"],
)

cc_test(
    name = "session_file_worker_test",
    size = "small",
    srcs = ["session_file_worker_test.cc"],
    deps = [
        ":session_file_worker",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "session_retention_test",
    size = "small",
    srcs = ["session_retention_test.cc"],
    deps = [
        ":session",
        "//talOS/events:session_manifest",
        "@googletest//:gtest_main",
    ],
)

# Retention lock safety (ENOLCK refusal-to-delete vs lockless roots) and
# racing ENOENT removal sweep (REQ-OPS-11).
cc_test(
    name = "launcher_retention_test",
    size = "small",
    srcs = ["launcher_retention_test.cc"],
    # Nine full Launcher::Run() sessions, each spawning describe probes and
    # members through the shell stubs; each spawn is two fork()s, and under
    # macOS ASan/TSan one fork costs about 30/375 ms (1.5 ms plain;
    # docs/BENCH_RESULTS.md), which puts the spawns near the 60 s small
    # timeout. Not measured for this target itself. The Linux sanitizer
    # legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":first_exec",
        ":launcher_lib",
        ":registry_cleanup",
        ":session",
        ":stop_signal_guard",
        "//talOS/introspection:describe",
        "//talOS/introspection:lock_file",
        "@googletest//:gtest_main",
    ],
)

# fork + exec into a process group with a guardian (or Win32 CreateProcessW +
# Job Object on Windows), and the child's reports.
cc_library(
    name = "spawn",
    srcs = select({
        "@platforms//os:windows": ["spawn_win.cc"],
        "//conditions:default": ["spawn.cc"],
    }),
    hdrs = ["spawn.h"],
    deps = [
        ":console_line",
        "//talOS/process",
    ],
)

# Drains every roster member's stdout and stderr into its <name>.log, and
# relays the launcher's own stdout and stderr (and talos.log) off its threads.
cc_library(
    name = "child_output",
    srcs = [
        "child_output.cc",
        "child_output_internal.h",
        "launcher_output.cc",
    ],
    hdrs = ["child_output.h"],
    implementation_deps = ["//talOS/process:signals_blocked"],
    deps = [
        ":console_line",
        ":spawn",
    ],
)

# LauncherOptions, the bundle manifest, and the roster a config names.
cc_library(
    name = "roster",
    srcs = ["roster.cc"],
    hdrs = ["roster.h"],
    implementation_deps = [
        "//talOS/configuration",
        "@tomlplusplus//:toml++",
    ],
    deps = [
        ":session",
        ":session_file_worker",
        ":supervision_policy",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/process:durable_sync",
    ],
)

# Phase one: --describe probes, the declared graph, its lint and segments.
cc_library(
    name = "describe_graph",
    srcs = [
        "describe_graph.cc",
        "describe_graph_lint.cc",
    ],
    hdrs = ["describe_graph.h"],
    linkopts = select({
        "@platforms//os:windows": ["-DEFAULTLIB:ws2_32.lib"],
        "//conditions:default": [],
    }),
    implementation_deps = [
        ":console_line",
        ":session",
        ":spawn",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/events:events_core",
        "//talOS/hardware:config",
        "//talOS/introspection:endpoint_key",
        "//talOS/schema:identity",
        "//talOS/schema:unit_suffix",
        "//talOS/telemetry:config_validation",
        "//talOS/telemetry:dashboard_layout",
        "@tomlplusplus//:toml++",
    ],
    deps = [
        ":roster",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/rtms",
    ],
)

# Real Python and hosted talos.cpp_node actuator-owner fixtures for
# python_period_test's Launcher --describe-only check (REQ-RT-23).
genrule(
    name = "python_period_py_motor_src",
    testonly = True,
    outs = ["python_period_py_motor.py"],
    cmd = """cat << 'EOF' > $@
import talos


class PythonMotor:
    def __init__(self, node):
        self.motor = talos.Motor(node, "lift")

    def update(self):
        self.motor.stop()
EOF
""",
    visibility = ["//visibility:private"],
)

talos_py_node(
    name = "python_period_py_motor",
    testonly = True,
    class_name = "PythonMotor",
    main = "python_period_py_motor.py",
    node_name = "arm",
    node_target = "//example/arm:node",
    visibility = ["//visibility:private"],
)

genrule(
    name = "python_period_cpp_motor_src",
    testonly = True,
    outs = ["python_period_cpp_motor.cc"],
    cmd = """cat << 'EOF' > $@
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

struct CppMotor {
  explicit CppMotor(talos::Node& node) : motor_{node, "lift"} {}
  void update() { motor_.stop(); }
  talos::Motor motor_;
};

TALOS_EXPORT_NODE(cpp_motor, CppMotor)
EOF
""",
    visibility = ["//visibility:private"],
)

talos_cc_shared_node(
    name = "libpython_period_cpp_motor.so",
    testonly = True,
    srcs = ["python_period_cpp_motor.cc"],
    visibility = ["//visibility:private"],
    deps = ["//talOS/devices"],
)

genrule(
    name = "python_period_hosted_motor_src",
    testonly = True,
    outs = ["python_period_hosted_motor.py"],
    cmd = """cat << 'EOF' > $@
import talos

HostedMotor = talos.cpp_node(
    "talOS/launcher/libpython_period_cpp_motor.so",
    "cpp_motor",
)
EOF
""",
    visibility = ["//visibility:private"],
)

talos_py_node(
    name = "python_period_hosted_motor",
    testonly = True,
    class_name = "HostedMotor",
    data = [":libpython_period_cpp_motor.so"],
    main = "python_period_hosted_motor.py",
    node_name = "arm",
    node_target = "//example/arm:node",
    visibility = ["//visibility:private"],
)

# The graph rule on a Python actuator owner's period, on parsed configs and
# hand-built descriptions.
cc_test(
    name = "python_period_test",
    size = "small",
    srcs = ["python_period_test.cc"],
    deps = [
        ":describe_graph",
        "//talOS/configuration",
        "//talOS/introspection:names",
        "@googletest//:gtest_main",
    ],
)

# Real talos_py_node / hosted talos.cpp_node actuator-owner binaries probed
# through Launcher --describe-only (REQ-RT-23). Split from python_period_test
# so the unit test stays enabled under ASan/TSan.
cc_test(
    name = "python_period_describe_test",
    size = "small",
    srcs = ["python_period_describe_test.cc"],
    data = [
        ":python_period_hosted_motor",
        ":python_period_py_motor",
        "//talOS/bridge:hardware_node",
    ],
    env = {
        "TALOS_BRIDGE": "$(rlocationpath //talOS/bridge:hardware_node)",
        "TALOS_HOSTED_MOTOR": "$(rlocationpath :python_period_hosted_motor)",
        "TALOS_PY_MOTOR": "$(rlocationpath :python_period_py_motor)",
    },
    # Spawns talos_py_node binaries; ctypes cannot initialize sanitizer
    # runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":describe_graph",
        ":launcher_lib",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_library(
    name = "describe_graph_test_support",
    testonly = True,
    hdrs = ["describe_graph_test_support.h"],
    deps = [
        ":describe_graph",
        ":roster",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "@googletest//:gtest",
    ],
)

# Tests for phase-1 graph and roster criticality rules (REQ-SAFE-28) and
# the lints: in process, calling DiscoverNodes and the lints directly.
cc_test(
    name = "describe_graph_test",
    size = "small",
    srcs = ["describe_graph_test.cc"],
    deps = [
        ":describe_graph",
        ":roster",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/events:events_core",
        "//talOS/introspection:names",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:testing",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
    ],
)

# The Studio probe's grace, a real poll timeout the probe must answer
# inside or be cut at (integration lane), kept out of describe_graph_test.
cc_test(
    name = "describe_graph_studio_probe_test",
    size = "small",
    srcs = ["describe_graph_studio_probe_test.cc"],
    tags = ["integration"],
    deps = [
        ":describe_graph",
        ":describe_graph_test_support",
        ":roster",
        "//talOS/introspection:names",
        "@googletest//:gtest_main",
    ],
)

# DescribeGraph and ProbeDescribe against shell stubs they fork and exec,
# which answer at once (integration lane), kept out of describe_graph_test.
cc_test(
    name = "describe_graph_process_test",
    size = "small",
    srcs = ["describe_graph_process_test.cc"],
    tags = ["integration"],
    deps = [
        ":describe_graph",
        ":describe_graph_test_support",
        ":roster",
        "//talOS/events:events_core",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "@googletest//:gtest_main",
    ],
)

# Each member's share of the session's event-log budget.
cc_library(
    name = "log_budget",
    srcs = ["log_budget.cc"],
    hdrs = ["log_budget.h"],
    implementation_deps = [
        "//talOS/configuration",
    ],
    deps = [
        ":describe_graph",
        "//talOS/bridge:messages",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/schema:identity",
    ],
)

# The split and its window as a pure function.
cc_test(
    name = "log_budget_split_test",
    size = "small",
    srcs = ["log_budget_split_test.cc"],
    deps = [
        ":log_budget",
        "@googletest//:gtest_main",
    ],
)

# The log files a log tool's inputs name, each once (log_dump,
# Studio's review).
cc_library(
    name = "log_inputs",
    srcs = ["log_inputs.cc"],
    hdrs = ["log_inputs.h"],
    visibility = ["//studio/review:__pkg__"],
    deps = ["//talOS/events:events_log"],
)

# One session's event logs streamed in time order, a fixed window per log,
# for log_dump and Studio's review.
cc_library(
    name = "log_merge",
    srcs = ["log_merge.cc"],
    hdrs = ["log_merge.h"],
    visibility = ["//studio/review:__pkg__"],
    deps = [
        "//talOS/events:events_core",
        "//talOS/events:events_log",
    ],
)

cc_test(
    name = "log_merge_test",
    size = "small",
    srcs = ["log_merge_test.cc"],
    deps = [
        ":log_inputs",
        ":log_merge",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "@googletest//:gtest_main",
    ],
)

# Restart backoff, budget and quarantine, and the stall, missing-row and
# construction kills, as functions of the supervision clock's times.
cc_library(
    name = "supervision_policy",
    srcs = ["supervision_policy.cc"],
    hdrs = ["supervision_policy.h"],
    deps = [":session"],
)

# The policy's decisions stepped by hand through simulated hours: no file,
# process or clock.
cc_test(
    name = "supervision_policy_test",
    size = "small",
    srcs = ["supervision_policy_test.cc"],
    deps = [
        ":roster",
        ":session",
        ":supervision_policy",
        "@googletest//:gtest_main",
    ],
)

# Holds a macOS IOKit PreventSystemSleep assertion for a running session
# (silent no-op on Linux; TODO.md DEPLOY-1).
cc_library(
    name = "sleep_guard",
    srcs = ["sleep_guard.cc"],
    hdrs = ["sleep_guard.h"],
    linkopts = select({
        "@platforms//os:macos": [
            "-Wl,-framework,IOKit",
            "-Wl,-framework,CoreFoundation",
        ],
        "//conditions:default": [],
    }),
)

cc_test(
    name = "sleep_guard_test",
    size = "small",
    srcs = ["sleep_guard_test.cc"],
    deps = [
        ":sleep_guard",
        "@googletest//:gtest_main",
    ],
)

# The supervisor (Launcher) and the Studio bridge it supervises.
cc_library(
    name = "launcher_lib",
    srcs = [
        "launcher.cc",
        "launcher_internal.h",
        "launcher_monitor.cc",
        "launcher_process.cc",
        "launcher_retention.cc",
        "launcher_shutdown.cc",
        "launcher_supervise.cc",
        "studio_bridge.cc",
    ],
    hdrs = [
        "launcher.h",
        "service_notifier.h",
        "studio_bridge.h",
    ],
    implementation_deps = [
        ":console_line",
        ":log_budget",
        ":sleep_guard",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/introspection:hardware_lint",
        "//talOS/introspection:lock_file",
        "//talOS/memory:shared_memory",
        "//talOS/process",
        "//talOS/protocol",
        "//talOS/rtms",
        "@tomlplusplus//:toml++",
    ],
    visibility = [
        "//bench/main_processor:__pkg__",
        "//studio:__subpackages__",
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = [
        ":child_output",
        ":describe_graph",
        ":file_digest",
        ":hardware_record",
        ":roster",
        ":session",
        ":session_file_worker",
        ":session_retention",
        ":spawn",
        ":supervision_policy",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
    ],
)

cc_binary(
    name = "launcher",
    srcs = ["main.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":launcher_lib",
        "//talOS/configuration:cli_flags",
    ],
)

# The hardware packet topics decoded with their wire codecs, for log_dump
# and Studio's review.
cc_library(
    name = "hardware_record",
    srcs = [
        "hardware_record.cc",
        "hardware_record_internal.h",
        "hardware_record_version.cc",
    ],
    hdrs = ["hardware_record.h"],
    implementation_deps = [
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "@nlohmann_json//:json",
    ],
    visibility = ["//studio/review:__pkg__"],
    deps = [
        "//talOS/bridge:messages",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:session_manifest",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/protocol:frame",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
    ],
)

cc_test(
    name = "hardware_record_test",
    size = "small",
    srcs = ["hardware_record_test.cc"],
    deps = [
        ":hardware_record",
        ":session",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/protocol",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_binary(
    name = "log_dump",
    srcs = ["log_dump.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":hardware_record",
        ":log_inputs",
        ":log_merge",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/schema:decode",
        "@nlohmann_json//:json",
    ],
)

# A status message with alert fields, for log_dump_test.
talos_messages(
    name = "alert_message",
    srcs = ["testdata/alert_message.fbs"],
    include_prefix = "alert_test",
    visibility = ["//visibility:private"],
)

# A message with an enum and an array, for log_dump_test's summary.
talos_messages(
    name = "summary_message",
    srcs = ["testdata/summary_message.fbs"],
    include_prefix = "summary_test",
    visibility = ["//visibility:private"],
)

cc_test(
    name = "log_dump_test",
    size = "small",
    srcs = ["log_dump_test.cc"],
    data = [":log_dump"],
    env = {"TALOS_LOG_DUMP": "$(rlocationpath :log_dump)"},
    # Spawns the instrumented log_dump binary across 18 cases; under macOS
    # TSan each fork+exec costs ~213 ms of kernel CPU (vs 3 ms plain), pushing
    # a small (60 s) test past its timeout on 3-vCPU hosted runners (TODO.md
    # CI-13). The Linux sanitizer legs still run this test.
    tags = ["no_macos_sanitizer"],
    deps = [
        ":alert_message",
        ":continuity_message",
        ":summary_message",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:gap_testing",
        "//talOS/hardware:codecs",
        "//talOS/protocol",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
        "@nlohmann_json//:json",
        "@rules_cc//cc/runfiles",
    ],
)

py_library(
    name = "session_report_lib",
    srcs = [
        "session_report_lib/__init__.py",
        "session_report_lib/analysis.py",
        "session_report_lib/metrics.py",
        "session_report_lib/records.py",
        "session_report_lib/render.py",
    ],
    visibility = ["//visibility:private"],
)

py_binary(
    name = "session_report",
    srcs = ["session_report.py"],
    data = [":log_dump"],
    visibility = ["//visibility:public"],
    deps = [
        ":session_report_lib",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "session_report_test",
    size = "small",
    srcs = [
        "session_report.py",
        "session_report_test.py",
    ],
    data = [
        ":log_dump",
        ":session_report",
        ":session_report_fixture",
        ":target_lane_probe",
    ],
    deps = [
        ":session_report_lib",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "session_report_analysis_test",
    size = "small",
    srcs = ["session_report_analysis_test.py"],
    deps = [":session_report_lib"],
)

# Real launched --sim --start-sim-gateway session verified with session_report
# --strict (REQ-RT-15). Split from session_report_test so the unit suite stays
# enabled under macOS sanitizers.
py_test(
    name = "session_report_live_test",
    size = "small",
    srcs = [
        "session_report.py",
        "session_report_live_test.py",
        "//talOS/build:sim_check.py",
    ],
    data = [
        ":launcher",
        ":log_dump",
        "//talOS/bridge:hardware_node",
        "//talOS/simulation:bench_motor",
        "//talOS/simulation:sim_gateway",
        "//talOS/teleop:node",
    ],
    env = {
        "LAUNCHER": "$(rlocationpath :launcher)",
    },
    legacy_create_init = False,
    main = "session_report_live_test.py",
    # Launches five processes and asserts wall-clock 5 ms cadence p99 < 10 ms
    # (session_report --strict): needs exclusive CPU and perf host
    # qualification (talOS/process/host_qualification.h), and sanitizer instrumentation cannot
    # hold the 5 ms wall-clock bound (cf. TODO.md CI-13). Runs locally via
    # `--config=perf` or `bazel test //...` (excluded from deterministic CI).
    tags = [
        "exclusive",
        "no_asan",
        "no_macos_sanitizer",
        "no_tsan",
        "perf",
    ],
    deps = [
        ":session_report_lib",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

# naming::IsTargetLane over stdin, for session_report_test's comparison of
# session_report.py's lane grammar with the authority.
cc_binary(
    name = "target_lane_probe",
    testonly = True,
    srcs = ["testdata/target_lane_probe.cc"],
    deps = ["//talOS/introspection:names"],
)

cc_binary(
    name = "session_report_fixture",
    testonly = True,
    srcs = ["testdata/session_report_fixture.cc"],
    # examples/robot_repo's session_report_test records its session with it.
    visibility = ["//visibility:public"],
    deps = [
        ":session",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:gap_testing",
        "//talOS/hardware:codecs",
    ],
)

# stop_paths <session> [--config robot.toml]: the lines docs/BENCH.md
# "Reading a trial" times each stop path between.
py_binary(
    name = "stop_paths",
    srcs = [
        "session_report.py",
        "stop_paths.py",
    ],
    data = [":log_dump"],
    visibility = ["//visibility:public"],
    deps = [
        ":session_report_lib",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "stop_paths_test",
    size = "small",
    srcs = ["stop_paths_test.py"],
    data = [
        ":stop_paths",
        ":stop_paths_fixture",
    ],
    deps = ["@rules_python//python/runfiles"],
)

cc_binary(
    name = "stop_paths_fixture",
    testonly = True,
    srcs = ["testdata/stop_paths_fixture.cc"],
    deps = [
        ":continuity_message",
        ":session",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:gap_testing",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/schema:identity",
    ],
)

# Binary .tlog header/record reader and node clock helper for Python tools.
py_library(
    name = "tlog_read",
    srcs = ["tlog_read.py"],
    visibility = ["//visibility:public"],
)

# Test-only harness support for a long simulation test telling a host's
# stall from the product's (README "Host stalls in a long test"; docs/
# TESTING.md §6.7): the bench soak's late timers, silences, host probe,
# process sampler and host attribution.
py_library(
    name = "host_stalls",
    testonly = True,
    srcs = ["host_stalls.py"],
    visibility = [
        "//bench/main_processor/simulation:__pkg__",
        "//frc/simulation:__pkg__",
    ],
    deps = [":tlog_read"],
)

# host_stalls' attribution rule and what it reads (REQ-SAFE-31): synthetic
# spans and .tlog files the test writes, no thread or clock.
py_test(
    name = "host_stalls_test",
    size = "small",
    srcs = ["host_stalls_test.py"],
    deps = [
        ":host_stalls",
        ":tlog_read",
    ],
)

# host_stalls.HostProbe, a real thread on a clock the test owns, and on
# macOS its time-constraint class request (integration lane).
py_test(
    name = "host_probe_test",
    size = "small",
    srcs = ["host_probe_test.py"],
    tags = ["integration"],
    deps = [":host_stalls"],
)

# bazel run //talOS/launcher:restart_latency -- --config <robot.toml> [...]
# Per-stage SIGKILL-to-first-request restart latency; see README "Restart
# latency". The config's nodes come from the workspace's bazel-bin.
py_binary(
    name = "restart_latency",
    srcs = ["restart_latency.py"],
    data = [":launcher"],
    visibility = ["//visibility:public"],
    deps = [
        ":tlog_read",
        "//talOS/build:udp_ports",
        "//talOS/introspection:lock_file_py",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "restart_latency_test",
    size = "small",
    srcs = [
        "restart_latency.py",
        "restart_latency_test.py",
    ],
    data = [":restart_latency_fixture"],
    deps = [
        ":tlog_read",
        "//talOS/build:udp_ports",
        "//talOS/introspection:lock_file_py",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

cc_binary(
    name = "restart_latency_fixture",
    testonly = True,
    srcs = ["testdata/restart_latency_fixture.cc"],
    deps = [
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
    ],
)

# Stub scripts for the launcher's process tests, executed once when written
# so the host's first-exec charge is not paid inside a probe deadline.
cc_library(
    name = "first_exec",
    testonly = True,
    hdrs = ["testdata/first_exec.h"],
)

# The launcher process tests' shared fixture config, describing stubs,
# endpoint shapes, and manifest.json read as JSON.
cc_library(
    name = "launcher_test_support",
    testonly = True,
    srcs = ["launcher_test_support.cc"],
    hdrs = ["launcher_test_support.h"],
    implementation_deps = [
        ":first_exec",
        "//talOS/events:session_manifest",
    ],
    deps = [
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/process:test_support",
        "@nlohmann_json//:json",
    ],
)

cc_test(
    name = "launcher_test_support_test",
    size = "small",
    srcs = ["launcher_test_support_test.cc"],
    deps = [
        ":describe_graph",
        ":launcher_test_support",
        ":session",
        "//talOS/introspection:describe",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

# The gateway's and the bridge's UDP ports for a launcher process test's
# controller link, below the OS ephemeral range.
cc_library(
    name = "udp_ports_testing",
    testonly = True,
    hdrs = ["testdata/udp_ports.h"],
)

# What the launcher's process tests wait on instead of a duration: the
# supervision loop's passes and a supervision clock the test moves ahead.
cc_library(
    name = "supervision_events",
    testonly = True,
    hdrs = ["testdata/supervision_events.h"],
    deps = [
        ":spawn",
        ":supervision_policy",
    ],
)

# Unlinks the test namespace's registry segment after a process test's last
# test, so the launcher's tests leave /dev/shm as they found it.
cc_library(
    name = "registry_cleanup",
    testonly = True,
    srcs = ["testdata/registry_cleanup.cc"],
    deps = [
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest",
    ],
    alwayslink = True,
)

# Gives SIGINT, SIGTERM and SIGHUP a do-nothing handler before a launcher
# test's main, so a test that signals its own process after a session's Run
# has returned (and put back the dispositions it found) does not end the test
# binary.
cc_library(
    name = "stop_signal_guard",
    testonly = True,
    srcs = ["testdata/stop_signal_guard.cc"],
    alwayslink = True,
)

# Shared process-test session harness, stub builders, synthetic log writers,
# and graph-error helpers for the split launcher_*_test targets.
cc_library(
    name = "launcher_process_test_support",
    testonly = True,
    srcs = ["launcher_process_test_support.cc"],
    hdrs = ["launcher_process_test_support.h"],
    implementation_deps = [
        "//talOS/events:events_log",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest",
        "@tomlplusplus//:toml++",
    ],
    deps = [
        ":launcher_lib",
        ":launcher_test_support",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/process:test_support",
    ],
)

cc_test(
    name = "launcher_test",
    size = "small",
    srcs = ["launcher_test.cc"],
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":first_exec",
        ":launcher_lib",
        ":launcher_process_test_support",
        ":launcher_test_support",
        ":log_budget",
        ":log_merge",
        ":registry_cleanup",
        ":session",
        ":stop_signal_guard",
        ":supervision_events",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/events:events_log",
        "//talOS/events:input_replay",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/introspection:lock_file",
        "//talOS/introspection:names",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@tomlplusplus//:toml++",
    ],
)

cc_test(
    name = "launcher_graph_test",
    size = "small",
    srcs = ["launcher_graph_test.cc"],
    data = ["//talOS/telemetry:node"],
    env = {
        "TALOS_TELEMETRY": "$(rlocationpath //talOS/telemetry:node)",
    },
    # 34 probe/graph process-spawning cases; two shards hold wall time well
    # inside the 60 s small limit under parallel runs.
    shard_count = 2,
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":launcher_process_test_support",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
        "@tomlplusplus//:toml++",
    ],
)

cc_test(
    name = "launcher_sessions_test",
    size = "small",
    srcs = ["launcher_sessions_test.cc"],
    data = [":other_namespace_launch"],
    env = {
        "TALOS_OTHER_NAMESPACE_LAUNCH": "$(rlocationpath :other_namespace_launch)",
    },
    # 27 session/retention/lock cases; two shards hold wall time well inside
    # the 60 s small limit under parallel runs.
    shard_count = 2,
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":launcher_process_test_support",
        ":launcher_test_support",
        ":registry_cleanup",
        ":session",
        ":stop_signal_guard",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:session_manifest",
        "//talOS/hardware:codecs",
        "//talOS/introspection:lock_file",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "//talOS/protocol",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "launcher_lifecycle_test",
    size = "small",
    srcs = ["launcher_lifecycle_test.cc"],
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":launcher_process_test_support",
        ":launcher_test_support",
        ":registry_cleanup",
        ":session",
        ":stop_signal_guard",
        ":supervision_events",
        "//talOS/process:test_support",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "launcher_bundle_remote_test",
    size = "small",
    srcs = ["launcher_bundle_remote_test.cc"],
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":file_digest",
        ":launcher_lib",
        ":launcher_process_test_support",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        "//talOS/configuration",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

# The launcher's log window reaching the real bridge and a node, against a
# gateway in the test process (REQ-OPS-32).
talos_cc_node(
    name = "budget_fast",
    srcs = ["testdata/budget_motor.cc"],
    node_name = "budget_fast",
    visibility = ["//visibility:private"],
    deps = ["//talOS/devices"],
)

cc_test(
    name = "log_budget_test",
    size = "small",
    srcs = ["log_budget_test.cc"],
    data = [
        ":budget_fast",
        "//talOS/bridge:hardware_node",
    ],
    env = {
        "TALOS_BRIDGE": "$(rlocationpath //talOS/bridge:hardware_node)",
        "TALOS_BUDGET_FAST": "$(rlocationpath :budget_fast)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":log_budget",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":udp_ports_testing",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/hardware:endpoint",
        "//talOS/hardware:sim_backend",
        "//talOS/introspection:describe",
        "//talOS/protocol",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# A node that sets its motor with no talos::Target (outputs_held_test).
talos_cc_node(
    name = "held_motor",
    srcs = ["testdata/held_motor.cc"],
    node_name = "held_motor",
    visibility = ["//visibility:private"],
    deps = ["//talOS/devices"],
)

# REQ-SAFE-41: a running node's registry row carries outputs_held while the
# flush holds its outputs, through the real bridge and talos::Run, against a
# gateway in the test process.
cc_test(
    name = "outputs_held_test",
    size = "small",
    srcs = ["outputs_held_test.cc"],
    data = [
        ":held_motor",
        "//talOS/bridge:hardware_node",
    ],
    env = {
        "TALOS_BRIDGE": "$(rlocationpath //talOS/bridge:hardware_node)",
        "TALOS_HELD_MOTOR": "$(rlocationpath :held_motor)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":udp_ports_testing",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:endpoint",
        "//talOS/hardware:sim_backend",
        "//talOS/introspection:registry",
        "//talOS/protocol",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

talos_cc_node(
    name = "alpha",
    srcs = ["testdata/construction_node.cc"],
    node_name = "alpha",
    visibility = ["//visibility:private"],
)

# Run as `alpha`: publishes an endpoint its --describe probe did not declare
# when its config sets `drift = 1`, or opens beta's teleop lane with an
# attribute its probe's lacks (or the reverse) as `lane` says
# (supervision_test's endpoint check).
talos_cc_node(
    name = "endpoint_drift",
    srcs = ["testdata/endpoint_drift_node.cc"],
    node_name = "alpha",
    node_target = "//example/alpha:node",
    visibility = ["//visibility:private"],
    deps = [
        ":continuity_message",
        "//talOS/devices",
        "//talOS/msgs:control",
    ],
)

# Run as `alpha`: loses one wake notification on its byte topic
# (supervision_test's strict report check).
talos_cc_node(
    name = "byte_wake_loss",
    srcs = ["testdata/byte_wake_loss_node.cc"],
    node_name = "alpha",
    node_target = "//example/alpha:node",
    visibility = ["//visibility:private"],
    deps = [
        "//talOS/rtms",
        "//talOS/rtms:wake",
        "//talOS/schema:identity",
    ],
)

# Run as `alpha`: a runtime start-up in which a SIGINT exits 1, before
# talos::Run installs the stop handlers (supervision_test's held stop).
talos_cc_node(
    name = "held_stop",
    srcs = ["testdata/held_stop_node.cc"],
    node_name = "alpha",
    node_target = "//example/alpha:node",
    visibility = ["//visibility:private"],
)

# A member that only keeps a registry row with the delivery-loss counts its
# command line gives (supervision_test's manifest check).
cc_binary(
    name = "delivery_loss_node",
    testonly = True,
    srcs = ["testdata/delivery_loss_node.cc"],
    deps = [
        "//talOS/events:events_core",
        "//talOS/introspection:registry",
    ],
)

# A Studio bridge stub that claims a registry row under --session-id and
# freezes on command (supervision_test's hung-bridge check).
cc_binary(
    name = "hanging_bridge",
    testonly = True,
    srcs = ["testdata/hanging_bridge.cc"],
    deps = [
        "//talOS/events:events_core",
        "//talOS/introspection:registry",
        "//talOS/process:realtime_outcome",
    ],
)

# A hardware_node stub that claims a registry row under --session-id and
# optionally marks kFlagQuiesced before stalling on shutdown
# (supervision_test's decoupled bridge-quiescence check).
cc_binary(
    name = "quiesce_bridge",
    testonly = True,
    srcs = ["testdata/quiesce_bridge.cc"],
    deps = [
        "//talOS/introspection:registry",
    ],
)

# Shared harness, stub builders, manifest/registry readers, and waits for the
# launcher supervision integration tests.
cc_library(
    name = "supervision_test_support",
    testonly = True,
    srcs = ["supervision_test_support.cc"],
    hdrs = ["supervision_test_support.h"],
    implementation_deps = [
        ":launcher_test_support",
        "//talOS/introspection:registry",
        "//talOS/process:runfile_test_support",
        "@tomlplusplus//:toml++",
    ],
    deps = [
        ":launcher_lib",
        ":supervision_events",
        "//talOS/introspection:describe",
        "//talOS/process:test_support",
    ],
)

cc_test(
    name = "supervision_test",
    size = "small",
    srcs = ["supervision_test.cc"],
    data = [":delivery_loss_node"],
    env = {
        "TALOS_DELIVERY_LOSS_NODE": "$(rlocationpath :delivery_loss_node)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":supervision_events",
        ":supervision_test_support",
        "//talOS/introspection:lock_file",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "//talOS/process:test_support",
        "//talOS/rtms:process_liveness",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "supervision_endpoints_test",
    size = "small",
    srcs = ["supervision_endpoints_test.cc"],
    data = [
        ":alpha",
        ":byte_wake_loss",
        ":delivery_loss_node",
        ":endpoint_drift",
        ":session_report",
        "//talOS/bridge:hardware_node",
    ],
    env = {
        "TALOS_BRIDGE": "$(rlocationpath //talOS/bridge:hardware_node)",
        "TALOS_BYTE_WAKE_LOSS_NODE": "$(rlocationpath :byte_wake_loss)",
        "TALOS_CONSTRUCTION_NODE": "$(rlocationpath :alpha)",
        "TALOS_DELIVERY_LOSS_NODE": "$(rlocationpath :delivery_loss_node)",
        "TALOS_ENDPOINT_DRIFT_NODE": "$(rlocationpath :endpoint_drift)",
        "TALOS_SESSION_REPORT": "$(rlocationpath :session_report)",
    },
    # HeartbeatingConstructorStillHasAFiniteDeadline waits out a real 3 s
    # construction deadline; two shards keep wall time well inside small.
    shard_count = 2,
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":first_exec",
        ":launcher_lib",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":supervision_events",
        ":supervision_test_support",
        ":udp_ports_testing",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "//talOS/protocol",
        "//talOS/rtms",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
        "@tomlplusplus//:toml++",
    ],
)

cc_test(
    name = "supervision_restarts_test",
    size = "small",
    srcs = ["supervision_restarts_test.cc"],
    data = [
        ":held_stop",
        "//talOS/bridge:hardware_node",
    ],
    env = {
        "TALOS_BRIDGE": "$(rlocationpath //talOS/bridge:hardware_node)",
        "TALOS_HELD_STOP_NODE": "$(rlocationpath :held_stop)",
    },
    # 29 process-spawning cases; two shards keep wall time well inside small.
    shard_count = 2,
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":supervision_events",
        ":supervision_test_support",
        ":udp_ports_testing",
        "//talOS/introspection:lock_file",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@tomlplusplus//:toml++",
    ],
)

cc_test(
    name = "supervision_bridge_wake_test",
    size = "small",
    srcs = ["supervision_bridge_wake_test.cc"],
    data = [
        ":delivery_loss_node",
        ":hanging_bridge",
    ],
    env = {
        "TALOS_DELIVERY_LOSS_NODE": "$(rlocationpath :delivery_loss_node)",
        "TALOS_HANGING_BRIDGE": "$(rlocationpath :hanging_bridge)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":first_exec",
        ":launcher_lib",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":supervision_events",
        ":supervision_test_support",
        "//talOS/introspection:lock_file",
        "//talOS/introspection:registry",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "supervision_shutdown_sim_test",
    size = "small",
    srcs = ["supervision_shutdown_sim_test.cc"],
    data = [
        ":alpha",
        ":delivery_loss_node",
        ":quiesce_bridge",
    ],
    env = {
        "TALOS_CONSTRUCTION_NODE": "$(rlocationpath :alpha)",
        "TALOS_DELIVERY_LOSS_NODE": "$(rlocationpath :delivery_loss_node)",
        "TALOS_QUIESCE_BRIDGE": "$(rlocationpath :quiesce_bridge)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":launcher_lib",
        ":registry_cleanup",
        ":stop_signal_guard",
        ":supervision_events",
        ":supervision_test_support",
        "//talOS/introspection:lock_file",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

# Whether a capped event log stopped or records on, from real logs.
cc_test(
    name = "capped_log_test",
    size = "small",
    srcs = ["capped_log_test.cc"],
    tags = ["integration"],
    deps = [
        ":launcher_lib",
        ":log_budget",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/introspection:describe",
        "@googletest//:gtest_main",
    ],
)

# A session whose stdout and stderr are closed or full and never read, a
# terminal hangup, and the signal dispositions and mask its children start
# with (REQ-OPS-33).
cc_test(
    name = "closed_output_test",
    size = "small",
    srcs = ["closed_output_test.cc"],
    data = [":signal_probe"],
    env = {"TALOS_SIGNAL_PROBE": "$(rlocationpath :signal_probe)"},
    # openpty: libutil before glibc 2.34, libc on macOS.
    linkopts = select({
        "@platforms//os:linux": ["-lutil"],
        "//conditions:default": [],
    }),
    # Each spawn is two fork()s; see launcher_test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":child_output",
        ":launcher_lib",
        ":launcher_test_support",
        ":registry_cleanup",
        ":stop_signal_guard",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

# The launcher binary SIGKILLed under a live roster of shell stubs: every
# member's process group, grandchildren included, dies with it (REQ-SAFE-30).
cc_test(
    name = "launcher_death_test",
    size = "small",
    srcs = ["launcher_death_test.cc"],
    data = [":launcher"],
    env = {"TALOS_LAUNCHER": "$(rlocationpath :launcher)"},
    tags = ["integration"],
    deps = [
        ":first_exec",
        "//talOS/introspection:describe",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Holds a launch's locks in the shared-memory namespace it is started in, for
# launcher_test's other-namespace retention case.
cc_binary(
    name = "other_namespace_launch",
    testonly = True,
    srcs = ["testdata/other_namespace_launch.cc"],
    deps = [":session"],
)

# Prints the signals it started with ignored or blocked.
cc_binary(
    name = "signal_probe",
    testonly = True,
    srcs = ["testdata/signal_probe.cc"],
)

# A publisher that kills itself (SIGKILL) on its first run and exits cleanly
# on its second, and a subscriber that logs what it receives: the launcher's
# session-owned segments keep the subscriber's topic across both.
talos_messages(
    name = "continuity_message",
    srcs = ["testdata/continuity_message.fbs"],
    include_prefix = "continuity_test",
    visibility = ["//visibility:private"],
)

talos_cc_node(
    name = "continuity_source",
    srcs = ["testdata/continuity_source.cc"],
    node_name = "continuity_source",
    visibility = ["//visibility:private"],
    deps = [":continuity_message"],
)

talos_cc_node(
    name = "continuity_sink",
    srcs = ["testdata/continuity_sink.cc"],
    node_name = "continuity_sink",
    visibility = ["//visibility:private"],
    deps = [":continuity_message"],
)

cc_test(
    name = "continuity_test",
    size = "small",
    srcs = ["continuity_test.cc"],
    data = [
        ":continuity_sink",
        ":continuity_source",
    ],
    env = {
        "TALOS_SOURCE_NODE": "$(rlocationpath :continuity_source)",
        "TALOS_SINK_NODE": "$(rlocationpath :continuity_sink)",
    },
    tags = ["integration"],
    deps = [
        ":continuity_message",
        ":first_exec",
        ":launcher_lib",
        ":registry_cleanup",
        ":stop_signal_guard",
        "//talOS/events:events_log",
        "//talOS/rtms",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# --replay-inputs: a producer recorded in a session, a consumer that was not
# in it, a sampler that was, a reader of the producer's topic as another type
# of the same size, a reader of the declared graph that keeps a record under
# its session, and a reader of a motor through the devices layer.
talos_messages(
    name = "replay_message",
    srcs = ["testdata/replay_message.fbs"],
    include_prefix = "replay_inputs_test",
    visibility = ["//visibility:private"],
)

talos_cc_node(
    name = "replay_source",
    srcs = ["testdata/replay_source.cc"],
    node_name = "replay_source",
    visibility = ["//visibility:private"],
    deps = [":replay_message"],
)

talos_cc_node(
    name = "replay_consumer",
    srcs = ["testdata/replay_consumer.cc"],
    node_name = "replay_consumer",
    visibility = ["//visibility:private"],
    deps = [":replay_message"],
)

talos_cc_node(
    name = "replay_sampler",
    srcs = ["testdata/replay_sampler.cc"],
    node_name = "replay_sampler",
    visibility = ["//visibility:private"],
    deps = [":replay_message"],
)

talos_cc_node(
    name = "replay_motor",
    srcs = ["testdata/replay_motor.cc"],
    node_name = "replay_motor",
    visibility = ["//visibility:private"],
    deps = [
        ":replay_message",
        "//talOS/devices",
    ],
)

talos_cc_node(
    name = "replay_impostor",
    srcs = ["testdata/replay_impostor.cc"],
    node_name = "replay_impostor",
    visibility = ["//visibility:private"],
    deps = [":replay_message"],
)

talos_cc_node(
    name = "replay_graph_reader",
    srcs = ["testdata/replay_graph_reader.cc"],
    node_name = "replay_graph_reader",
    visibility = ["//visibility:private"],
    deps = [
        ":replay_message",
        "//talOS/introspection:describe",
        "//talOS/node:access",
    ],
)

cc_test(
    name = "replay_inputs_test",
    size = "small",
    srcs = ["replay_inputs_test.cc"],
    data = [
        ":replay_consumer",
        ":replay_graph_reader",
        ":replay_impostor",
        ":replay_motor",
        ":replay_sampler",
        ":replay_source",
    ],
    env = {
        "TALOS_SOURCE_NODE": "$(rlocationpath :replay_source)",
        "TALOS_CONSUMER_NODE": "$(rlocationpath :replay_consumer)",
        "TALOS_IMPOSTOR_NODE": "$(rlocationpath :replay_impostor)",
        "TALOS_GRAPH_READER_NODE": "$(rlocationpath :replay_graph_reader)",
        "TALOS_SAMPLER_NODE": "$(rlocationpath :replay_sampler)",
        "TALOS_MOTOR_NODE": "$(rlocationpath :replay_motor)",
    },
    # Each spawn is two fork()s; under macOS ASan/TSan one fork costs about
    # 30/375 ms (1.5 ms plain), so session timing windows cannot hold there.
    # The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":first_exec",
        ":launcher_lib",
        ":registry_cleanup",
        ":replay_message",
        ":spawn",
        ":stop_signal_guard",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/events",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:gap_testing",
        "//talOS/hardware:codecs",
        "//talOS/protocol",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Input replay reads the session manifest the launcher's own writer wrote.
cc_test(
    name = "manifest_replay_test",
    size = "small",
    srcs = ["manifest_replay_test.cc"],
    deps = [
        ":replay_message",
        ":session",
        "//talOS/events",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:input_replay",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "launcher_adversarial_test_support",
    testonly = True,
    hdrs = ["launcher_adversarial_test_support.h"],
    deps = ["@googletest//:gtest"],
)

# Adversarial boundary tests in process: bundle loading, watchdog intervals,
# a probe's timeout bound and JSON UTF-8 escaping.
cc_test(
    name = "launcher_adversarial_test",
    size = "small",
    srcs = ["launcher_adversarial_test.cc"],
    deps = [
        ":describe_graph",
        ":launcher_adversarial_test_support",
        ":launcher_lib",
        ":roster",
        ":session",
        "//talOS/introspection:describe",
        "@googletest//:gtest_main",
    ],
)

# Adversarial boundary tests that spawn processes: SpawnProcess and its
# guardian's pipes, a probe with a closed stop descriptor, and the launcher
# binary's numeric flag validation. Every case forks (integration lane).
cc_test(
    name = "launcher_adversarial_process_test",
    size = "small",
    srcs = ["launcher_adversarial_process_test.cc"],
    data = [":launcher"],
    env = {"TALOS_LAUNCHER": "$(rlocationpath :launcher)"},
    # Every case spawns real processes, and each spawn is two fork()s; see
    # launcher_test. SpawnGuardianClosesInheritedFdsBeforeReturn alone took
    # 51.8 s of this small (60 s) test under macOS TSan on a hosted runner
    # (TODO.md CI-13). The Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":describe_graph",
        ":launcher_adversarial_test_support",
        ":launcher_lib",
        ":roster",
        ":spawn",
        "//talOS/introspection:describe",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Edge-case regression tests for SpawnFailed exit propagation, RefuseLaunch
# stdout draining and session lock refresh, StudioBridge::Finish exit_code,
# and PublishedEndpoints with zero runtime sources (REQ-OPS-06, REQ-OPS-08,
# REQ-OPS-30, REQ-OPS-33, REQ-CONTRACT-11, REQ-SAFE-29).
cc_test(
    name = "launcher_edge_test",
    size = "small",
    srcs = ["launcher_edge_test.cc"],
    data = [":delivery_loss_node"],
    env = {"TALOS_DELIVERY_LOSS_NODE": "$(rlocationpath :delivery_loss_node)"},
    # Every case spawns real processes (integration lane). Each spawn is
    # two fork()s; see launcher_test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":child_output",
        ":first_exec",
        ":launcher_lib",
        ":registry_cleanup",
        ":session",
        ":spawn",
        ":stop_signal_guard",
        ":supervision_events",
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "//talOS/introspection:lock_file",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Regression tests for interactive simulation launcher wiring:
# --sim-ds-port-file handoff between sim_gateway and studio_bridge and
# [studio].field_glb -> --field-glb forwarding (REQ-DEV-05, REQ-DEV-56,
# REQ-SAFE-35).
cc_test(
    name = "studio_sim_wiring_test",
    size = "small",
    srcs = ["studio_sim_wiring_test.cc"],
    # Spawns shell stubs via Launcher::Run() and StudioBridge::Start(); each
    # spawn is two fork()s, so macOS sanitizer timing windows do not hold.
    # Linux sanitizer legs still run this test.
    tags = [
        "integration",
        "no_macos_sanitizer",
    ],
    deps = [
        ":child_output",
        ":first_exec",
        ":launcher_lib",
        ":registry_cleanup",
        ":roster",
        ":stop_signal_guard",
        ":supervision_events",
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "@googletest//:gtest_main",
    ],
)

# graph.json's one golden: GraphToJson's output for a fixed graph, held byte
# for byte here and parsed by //studio:declared_test (REQ-CONTRACT-29).
cc_test(
    name = "graph_json_golden_test",
    size = "small",
    srcs = ["graph_json_golden_test.cc"],
    data = ["testdata/graph_golden.json"],
    env = {"TALOS_GRAPH_GOLDEN": "$(rlocationpath testdata/graph_golden.json)"},
    deps = [
        ":describe_graph",
        "//talOS/events:events_core",
        "//talOS/introspection:names",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# The same golden in the output tree, where //studio's js_test reads data
# (it cannot copy another package's source files itself).
copy_to_bin(
    name = "graph_golden",
    srcs = ["testdata/graph_golden.json"],
    visibility = ["//studio:__pkg__"],
)
