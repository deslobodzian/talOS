load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")

# manifest_sync_test (sync_manifest.bzl) runs the script as its main;
# //bench/main_processor:bundle_test, :relocation_bundle_test,
# :install_check_test and :warm_up_test install bundles with deploy.sh; a robot
# repository's trace_test runs trace.py as its main
# (examples/robot_repo/BUILD.bazel).
exports_files([
    "deploy.sh",
    "deploy_helper.py",
    "deploy_vision_sign.py",
    "remote_agent.py",
    "robot.py",
    "setup.py",
    "setup_win.py",
    "sync_manifest.bzl",
    "sync_manifest.py",
    "trace.py",
    "workspace_status.py",
])

# Modular implementation of //tools:new_subsystem (templates, workspace layout,
# Starlark BUILD editing, package assembly, and Next: guidance).
py_library(
    name = "scaffold_lib",
    srcs = [
        "scaffold/__init__.py",
        "scaffold/common.py",
        "scaffold/guidance.py",
        "scaffold/packages.py",
        "scaffold/standalone_robot.py",
        "scaffold/starlark_edit.py",
        "scaffold/templates_cpp.py",
        "scaffold/templates_estimator.py",
        "scaffold/templates_py.py",
        "scaffold/templates_roller.py",
        "scaffold/templates_toml.py",
        "scaffold/workspace.py",
    ],
    deps = [":sync_manifest_lib"],
)

# bazel run //tools:new_subsystem -- <name> --lang cpp|py [--type T [--raw]] (--robot R | --standalone DIR) [--dry-run]
# Writes a node package under <robot>/main_processor/<name>/, adds it to that
# robot's robot.toml and regenerates its manifest, or scaffolds a standalone
# Bzlmod repo. From a robot repository, `bazel run @talos//tools:new_subsystem
# -- <name> --lang cpp|py [--config PATH] [--package-dir DIR]` does the same
# there, naming talOS by @talos//.
py_binary(
    name = "new_subsystem",
    srcs = ["new_subsystem.py"],
    deps = [
        ":scaffold_lib",
        ":sync_manifest_lib",
    ],
)

# naming::CheckNodeName's verdict on each name read from stdin, which
# new_subsystem_test compares with new_subsystem.check_node_name.
cc_binary(
    name = "node_name_verdicts",
    testonly = True,
    srcs = ["node_name_verdicts.cc"],
    deps = ["//talOS/introspection:names"],
)

py_test(
    name = "convert_path_to_field_centre_test",
    size = "small",
    srcs = [
        "convert_path_to_field_centre.py",
        "convert_path_to_field_centre_test.py",
    ],
)

py_test(
    name = "new_subsystem_test",
    size = "small",
    srcs = [
        "new_subsystem.py",
        "new_subsystem_test.py",
        "scaffold/roller_wire_sim_test.py",
    ],
    data = [
        ":node_name_verdicts",
        # plan_standalone reads them from the talOS root it is given.
        "//:.bazelversion",
        "//:talos.bazelrc",
        "//talOS/configuration:config_parser.h",
        "//talOS/hardware:config.h",
        "//talOS/introspection:names.h",
        "//talOS/launcher:roster.h",
        "//tools/scaffold_testdata/gripper:golden",
        "//tools/scaffold_testdata/localizer:golden",
        "//tools/scaffold_testdata/position_cpp:golden",
        "//tools/scaffold_testdata/position_py:golden",
        "//tools/scaffold_testdata/position_raw_cpp:golden",
        "//tools/scaffold_testdata/position_raw_py:golden",
        "//tools/scaffold_testdata/py_localizer:golden",
        "//tools/scaffold_testdata/roller_cpp:golden",
        "//tools/scaffold_testdata/roller_py:golden",
        "//tools/scaffold_testdata/scaffold_py:golden",
        "@wrist//:scaffold_files",
    ],
    env = {"NODE_NAME_VERDICTS": "$(rootpath :node_name_verdicts)"},
    legacy_create_init = False,
    main = "new_subsystem_test.py",
    # Its only instrumented code is the configuration resolver, which it
    # starts about 70 times (three per scaffold's plan). Under TSan on the
    # hosted macOS runner each start costs most of a second, past the small
    # timeout; plain it takes 0.2 s. The resolver starts no
    # thread; its library runs under TSan in //talOS/configuration:test and
    # :config_fuzz_test.
    tags = ["no_tsan"],  # ~70 resolver starts; single-threaded; see above
    deps = [
        ":scaffold_lib",
        ":sync_manifest_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# hardware::kMaxDioChannel and MxpPwmSharedDio's verdict on every PWM
# channel, which new_subsystem_pins_test compares with new_subsystem's copy.
cc_binary(
    name = "dio_pin_verdicts",
    testonly = True,
    srcs = ["dio_pin_verdicts.cc"],
    deps = ["//talOS/hardware:config"],
)

py_test(
    name = "new_subsystem_pins_test",
    size = "small",
    srcs = [
        "new_subsystem.py",
        "new_subsystem_pins_test.py",
    ],
    data = [":dio_pin_verdicts"],
    env = {"DIO_PIN_VERDICTS": "$(rootpath :dio_pin_verdicts)"},
    legacy_create_init = False,
    main = "new_subsystem_pins_test.py",
    deps = [
        ":scaffold_lib",
        ":sync_manifest_lib",
    ],
)

# bazel run //tools:new_robot -- <name> --standalone DIR
# Creates DIR, outside this checkout, as a robot repository depending on
# talOS: a copy of examples/robot_repo as new_robot.py's TEMPLATE places it.
# bazel run //tools:new_robot -- <name> --mechanism M --lang cpp|py [--dir DIR]
# Writes a robot directory at the workspace root, like bench/ (or under
# bench/, examples/ or an in-tree robot with --dir): its
# configuration (teleop, telemetry),
# generated manifest, graph test and bundle, and its first mechanism through
# new_subsystem.
py_binary(
    name = "new_robot",
    srcs = [
        # --dir is held to the layer checks' robot code roots.
        "check_layers.py",
        "new_robot.py",
        "new_subsystem.py",
        # An in-tree robot's row in docs/REQUIREMENTS.md's package scope.
        "trace.py",
    ],
    deps = [
        ":bazel_query",
        ":layers_lib",
        ":scaffold_lib",
        ":sync_manifest_lib",
        ":trace_lib",
    ],
)

py_test(
    name = "new_robot_test",
    size = "small",
    srcs = [
        "check_layers.py",
        "check_node_matrix.py",
        "lint_test_time.py",
        "new_robot.py",
        "new_robot_test.py",
        "new_subsystem.py",
        "trace.py",
    ],
    data = [
        "//talOS/bridge:hardware_node",
        "//talOS/launcher",
        "//talOS/telemetry:node",
        "//talOS/teleop:node",
        # new_subsystem's C++ velocity and position mechanisms, built.
        "//tools/scaffold_testdata/gripper:node",
        "//tools/scaffold_testdata/position_cpp:node",
        # Its message modules, under the generated Python node.
        "//tools/scaffold_testdata/scaffold_py:node",
    ],
    legacy_create_init = False,
    main = "new_robot_test.py",
    # The launcher runs a Python node, which cannot load the sanitizer
    # runtimes through ctypes.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":bazel_query",
        ":layers_lib",
        ":node_matrix_lib",
        ":scaffold_lib",
        ":sync_manifest_lib",
        ":test_support",
        ":test_time_lib",
        ":trace_lib",
        "//talOS/python:talos",
        "@rules_python//python/runfiles",
    ],
)

# A scaffolded velocity and position mechanism, edited as their `Next:` says,
# reach their teleop goals under sim_gateway --physics, and a --no-mechanism
# robot runs there with no alert, reject or fault. Over 5 s, e2e lane: once
# each session is up, the test runs it for `Next:`'s 8 s mode and joystick
# schedule and 3 s more in real time (the gateway has no
# faster-than-real-time mode), timed from the schedules' start.
py_test(
    name = "scaffold_sim_test",
    size = "medium",
    timeout = "short",
    srcs = [
        "check_layers.py",
        "check_node_matrix.py",
        "lint_test_time.py",
        "new_robot.py",
        "new_robot_test.py",
        "new_subsystem.py",
        "scaffold_sim_test.py",
        "trace.py",
        # Its wait for a session to be up, and its ordered stop.
        "//talOS/build:sim_check.py",
    ],
    data = [
        "//talOS/bridge:hardware_node",
        "//talOS/launcher",
        "//talOS/launcher:log_dump",
        "//talOS/simulation:sim_gateway",
        "//talOS/telemetry:node",
        "//talOS/teleop:node",
        "//tools/scaffold_testdata/gripper:node",
        "//tools/scaffold_testdata/position_cpp:node",
    ],
    legacy_create_init = False,
    main = "scaffold_sim_test.py",
    # Avoid PyCompile action-key collisions on shared tools/*.py srcs when
    # resource tags (cpu:4) differ from other targets referencing them.
    precompile = "disabled",
    # Launches six instrumented processes per session (two fork()s + exec per
    # spawn); under macOS TSan on a 3-vCPU hosted runner start-up takes ~1 s
    # per member and overruns the 15 s ready wait (TODO.md CI-13). The Linux
    # sanitizer legs still run this test.
    tags = [
        "cpu:4",
        "e2e",
        "no_macos_sanitizer",
    ],
    deps = [
        ":bazel_query",
        ":layers_lib",
        ":node_matrix_lib",
        ":scaffold_lib",
        ":sync_manifest_lib",
        ":test_support",
        ":test_time_lib",
        ":trace_lib",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

# A scaffolded node's binary replays its own logged simulated run without
# divergence: one target per language, so the generated node tests spawn no
# binary.
py_test(
    name = "scaffold_replay_cc_test",
    size = "small",
    srcs = ["scaffold_replay_test.py"],
    data = [
        "//tools/scaffold_testdata/gripper:golden",
        "//tools/scaffold_testdata/gripper:node",
    ],
    env = {"NODE_BINARY": "$(rlocationpath //tools/scaffold_testdata/gripper:node)"},
    legacy_create_init = False,
    main = "scaffold_replay_test.py",
    deps = ["@rules_python//python/runfiles"],
)

py_test(
    name = "scaffold_replay_py_test",
    size = "small",
    srcs = ["scaffold_replay_test.py"],
    data = [
        "//tools/scaffold_testdata/scaffold_py:golden",
        "//tools/scaffold_testdata/scaffold_py:node",
    ],
    env = {"NODE_BINARY": "$(rlocationpath //tools/scaffold_testdata/scaffold_py:node)"},
    legacy_create_init = False,
    main = "scaffold_replay_test.py",
    # The node's ctypes host cannot initialize sanitizer runtimes.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = ["@rules_python//python/runfiles"],
)

# Shared unittest sharding loader for sharded py_test targets under tools/.
py_library(
    name = "sharded_test_loader",
    srcs = ["sharded_test_loader.py"],
)

# Shared stdlib-only scaffolding for tools/ Python tests: write_tree,
# ScratchGitRepo, FakeBinDir and run_cli.
py_library(
    name = "test_support",
    testonly = True,
    srcs = ["test_support.py"],
)

py_test(
    name = "test_support_test",
    size = "small",
    srcs = ["test_support_test.py"],
    legacy_create_init = False,
    deps = [":test_support"],
)

# ./sim.sh on a stub bazel, resolver, gradlew and launcher so nothing real
# builds or starts: --config path resolution and refusals (missing, outside the
# repository, ambiguous, stale manifest, resolver errors), failed-build
# diagnostics, WPILib pre-/post-build session-lock checks (including stale
# pre-build launcher fallback), CLI flags (--duration-s, --http-port default
# from [studio] http_port, --mode-schedule, --joystick-schedule, --gateway-arg,
# default log dir), stop signals during the WPILib wait, clean launcher exit
# skipping teardown sleep, and Studio wait early exit. Sharded across 4 actions
# to stay well under the fast lane's 5 s budget on CI.
py_test(
    name = "sim_sh_test",
    size = "small",
    srcs = [
        "sim_sh_test.py",
        "sim_sh_test_support.py",
    ],
    data = ["//:sim.sh"],
    legacy_create_init = False,
    shard_count = 4,
    deps = [
        ":sharded_test_loader",
        ":sync_manifest_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# ./sim.sh's stop on the real clock, in the same stub workspace: it waits
# about 2.4 s for a stub launcher's orderly stop after SIGTERM, still waits
# for it when a second stop signal arrives during its teardown, still stops
# when its stop reaches a child it is forking (Linux), stops promptly during
# the build, graph wait, Studio wait and before the main loop, times how soon
# it leaves after gradlew exits early, and kills its sim.sh groups on SIGTERM
# (integration lane).
py_test(
    name = "sim_sh_stop_test",
    size = "small",
    srcs = [
        "sim_sh_stop_test.py",
        "sim_sh_test_support.py",
    ],
    data = ["//:sim.sh"],
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        ":sync_manifest_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# bazel run //tools:sync_manifest -- [--check] <robot.toml>...
# Writes <stem>_manifest.bzl (NODES, CONFIG_FILES) beside each robot config.
py_binary(
    name = "sync_manifest",
    srcs = ["sync_manifest.py"],
    data = ["//talOS/configuration:resolve"],
    visibility = ["//talOS/build:__pkg__"],
    deps = ["@rules_python//python/runfiles"],
)

py_library(
    name = "sync_manifest_lib",
    srcs = ["sync_manifest.py"],
    data = ["//talOS/configuration:resolve"],
    deps = ["@rules_python//python/runfiles"],
)

py_test(
    name = "sync_manifest_test",
    size = "small",
    srcs = ["sync_manifest_test.py"],
    data = ["//talOS/configuration:resolution_cases"],
    legacy_create_init = False,
    # Runs the resolver binary once per case (about 65 runs); under macOS
    # TSan each start costs about a second, past the small timeout. The
    # resolver starts no threads, so TSan finds nothing here; ASan still
    # runs it.
    tags = ["no_tsan"],
    deps = [":sync_manifest_lib"],
)

# Cohesive modules backing tools/check_node_matrix.py (REQ-DEV-25).
py_library(
    name = "node_matrix_lib",
    srcs = [
        "node_matrix/__init__.py",
        "node_matrix/common.py",
        "node_matrix/cpp_cases.py",
        "node_matrix/cpp_parse.py",
        "node_matrix/discovery.py",
        "node_matrix/matrix.py",
        "node_matrix/py_analysis.py",
    ],
    deps = [
        ":build_ast_eval",
        ":cpp_lex",
        ":layers_lib",
        ":trace_lib",
    ],
)

# bazel run //tools:check_node_matrix -- [--baseline FILE] [PATH...]
# Reports each node test's matrix cases (tools/check_node_matrix.py): present, may
# skip (case 12), n/a with its reason, covered by a parity run, or missing
# (exit 1). CI (the lint job) runs it with
# --baseline check_node_matrix_baseline.txt, the missing cases that may only
# shrink. It reads preprocessor literals as trace.py does.
py_binary(
    name = "check_node_matrix",
    srcs = ["check_node_matrix.py"],
    deps = [":node_matrix_lib"],
)

py_test(
    name = "check_node_matrix_test",
    size = "small",
    srcs = [
        "check_node_matrix.py",
        "check_node_matrix_test.py",
        "new_subsystem.py",
    ],
    legacy_create_init = False,
    main = "check_node_matrix_test.py",
    deps = [
        ":node_matrix_lib",
        ":scaffold_lib",
        ":sync_manifest_lib",
    ],
)

# The `bazel query --keep_going` exit-3 classifier check_layers.py and
# slow_tests.py share.
py_library(
    name = "bazel_query",
    srcs = ["bazel_query.py"],
)

# Shared stdlib-only git workspace, tracked-file, and merge-base helpers.
py_library(
    name = "git_workspace",
    srcs = ["git_workspace.py"],
)

# Canonical stdlib-only C++ comment/string/raw-string/pp-number lexer.
py_library(
    name = "cpp_lex",
    srcs = ["cpp_lex.py"],
)

# Shared stdlib-only Starlark BUILD AST walker and Bazel label normalizer.
py_library(
    name = "build_ast_eval",
    srcs = ["build_ast_eval.py"],
)

# Unit tests for shared tools helpers (git_workspace, cpp_lex, build_ast_eval).
py_test(
    name = "shared_tools_test",
    size = "small",
    srcs = ["shared_tools_test.py"],
    legacy_create_init = False,
    deps = [
        ":build_ast_eval",
        ":cpp_lex",
        ":git_workspace",
    ],
)

# Cohesive modules backing tools/check_layers.py (REQ-DEV-25).
py_library(
    name = "layers_lib",
    srcs = [
        "layers/__init__.py",
        "layers/bazel_checks.py",
        "layers/cpp_scan.py",
        "layers/mujoco.py",
        "layers/policy.py",
        "layers/public_deps.py",
        "layers/python_objects.py",
        "layers/python_scan.py",
        "layers/starlark.py",
    ],
    deps = [
        ":bazel_query",
        ":build_ast_eval",
        ":cpp_lex",
        ":git_workspace",
    ],
)

# bazel run //tools:check_layers -- [--source-only] [--root DIR]
# python3 tools/check_layers.py (CI: the Linux job, after the build) and
# python3 tools/check_layers.py --source-only (tools/source_lints.sh)
# Checks the Bazel graph against ARCHITECTURE.md's layers with bazel query,
# and scans C++ node sources outside talOS/ for REQ-SAFE-27 bypasses.
py_binary(
    name = "check_layers",
    srcs = ["check_layers.py"],
    data = [
        "//talOS/node_api:abi_headers",
        "//talOS/python:talos_py_sources",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":bazel_query",
        ":layers_lib",
        "@rules_python//python/runfiles",
    ],
)

py_library(
    name = "check_layers_test_support",
    testonly = True,
    srcs = ["check_layers_test_support.py"],
    deps = [":layers_lib"],
)

py_test(
    name = "check_layers_test",
    size = "small",
    srcs = ["check_layers_test.py"],
    legacy_create_init = False,
    deps = [
        ":check_layers_test_support",
        ":layers_lib",
    ],
)

py_test(
    name = "check_layers_cpp_sources_test",
    size = "small",
    srcs = ["check_layers_cpp_sources_test.py"],
    legacy_create_init = False,
    deps = [
        ":check_layers_test_support",
        ":layers_lib",
    ],
)

py_test(
    name = "check_layers_starlark_test",
    size = "small",
    srcs = ["check_layers_starlark_test.py"],
    legacy_create_init = False,
    deps = [
        ":check_layers_test_support",
        ":layers_lib",
    ],
)

py_test(
    name = "check_layers_python_test",
    size = "small",
    srcs = [
        "check_layers.py",
        "check_layers_python_test.py",
    ],
    data = [
        ":check_layers",
        "//talOS/node_api:abi_headers",
        "//talOS/python:talos_py_sources",
    ],
    legacy_create_init = False,
    main = "check_layers_python_test.py",
    deps = [
        ":bazel_query",
        ":layers_lib",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "check_layers_public_deps_test",
    size = "small",
    srcs = ["check_layers_public_deps_test.py"],
    legacy_create_init = False,
    deps = [":layers_lib"],
)

py_test(
    name = "check_layers_standalone_test",
    size = "small",
    srcs = [
        "check_layers.py",
        "check_layers_standalone_test.py",
    ],
    data = [
        ":check_layers",
        "//talOS/node_api:abi_headers",
        "//talOS/python:talos_py_sources",
    ],
    legacy_create_init = False,
    main = "check_layers_standalone_test.py",
    deps = [
        ":bazel_query",
        ":layers_lib",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "check_layers_cli_allowlist_test",
    size = "small",
    srcs = [
        "check_layers.py",
        "check_layers_cli_allowlist_test.py",
    ],
    legacy_create_init = False,
    main = "check_layers_cli_allowlist_test.py",
    deps = [
        ":bazel_query",
        ":layers_lib",
    ],
)

# Cohesive modules backing tools/lint_test_time.py (REQ-DEV-25).
py_library(
    name = "test_time_lib",
    srcs = [
        "test_time/__init__.py",
        "test_time/build_graph.py",
        "test_time/engine.py",
        "test_time/lex.py",
        "test_time/scanner.py",
    ],
    deps = [
        ":build_ast_eval",
        ":cpp_lex",
        ":git_workspace",
        ":trace_lib",
    ],
)

# bazel run //tools:lint_test_time -- [--base REV] [--root DIR] [--allowlist PATH]
# python3 tools/lint_test_time.py (CI: the lint job)
# No wall clock in tests or node code, no test retries; exceptions with their
# reasons in lint_test_time_allowlist.txt.
py_binary(
    name = "lint_test_time",
    srcs = ["lint_test_time.py"],
    visibility = ["//visibility:public"],
    deps = [
        ":git_workspace",
        ":test_time_lib",
    ],
)

py_library(
    name = "lint_test_time_test_support",
    testonly = True,
    srcs = ["lint_test_time_test_support.py"],
    deps = [":test_time_lib"],
)

py_test(
    name = "lint_test_time_test",
    size = "small",
    srcs = [
        "lint_test_time.py",
        "lint_test_time_test.py",
    ],
    legacy_create_init = False,
    main = "lint_test_time_test.py",
    deps = [
        ":git_workspace",
        ":lint_test_time_test_support",
        ":test_time_lib",
    ],
)

py_test(
    name = "lint_test_time_node_test",
    size = "small",
    srcs = [
        "lint_test_time.py",
        "lint_test_time_node_test.py",
    ],
    legacy_create_init = False,
    main = "lint_test_time_node_test.py",
    deps = [
        ":git_workspace",
        ":lint_test_time_test_support",
        ":test_time_lib",
    ],
)

# Cohesive modules backing tools/check_testing_rules.py (REQ-DEV-25).
py_library(
    name = "testing_rules_lib",
    srcs = [
        "testing_rules/__init__.py",
        "testing_rules/build_rules.py",
        "testing_rules/common.py",
        "testing_rules/pid_names.py",
        "testing_rules/pid_ports.py",
        "testing_rules/starlark.py",
        "testing_rules/tautologies.py",
    ],
    deps = [
        ":build_ast_eval",
        ":cpp_lex",
    ],
)

# python3 tools/check_testing_rules.py (CI: the lint job)
# Enforces host-qualification rules (perf targets depend unconditionally on
# //talOS/process:host_qualification, use StallMeter, and record
# host_unqualified/[HOST_UNQUALIFIED]), §8.2 (e2e/soak targets and
# talos_sim_test preserve failure artifacts under TEST_UNDECLARED_OUTPUTS_DIR)
# and §6.4 (no test computes a number from a process id).
py_test(
    name = "check_testing_rules_test",
    size = "small",
    srcs = [
        "check_testing_rules.py",
        "check_testing_rules_test.py",
    ],
    legacy_create_init = False,
    main = "check_testing_rules_test.py",
    deps = [
        ":git_workspace",
        ":testing_rules_lib",
    ],
)

# tools/format.sh --check (tools/prepush.sh; CI: the clang-format job)
# lists the C/C++ files changed since the base, untracked ones included. The
# test runs it on a throwaway repository with a stub clang-format.
py_test(
    name = "format_test",
    size = "small",
    srcs = ["format_test.py"],
    data = [
        "clang18.sh",
        "format.sh",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# bazel run //tools:check_links -- [--root DIR]
# python3 tools/check_links.py (CI: the lint job)
# Every relative markdown link and #anchor in the tracked files resolves.
py_binary(
    name = "check_links",
    srcs = ["check_links.py"],
    visibility = ["//visibility:public"],
    deps = [":git_workspace"],
)

py_test(
    name = "check_links_test",
    size = "small",
    srcs = [
        "check_links.py",
        "check_links_test.py",
    ],
    legacy_create_init = False,
    main = "check_links_test.py",
    deps = [":git_workspace"],
)

# python3 tools/check_todo_citations.py (CI: the lint job)
# Every TODO.md entry a tracked file cites is an open entry of TODO.md;
# known citations in todo_citations_baseline.txt, which may only shrink.
# The test runs the script on throwaway git repositories (git must be on
# PATH).
py_test(
    name = "check_todo_citations_test",
    size = "small",
    srcs = [
        "check_todo_citations.py",
        "check_todo_citations_test.py",
    ],
    legacy_create_init = False,
    main = "check_todo_citations_test.py",
    deps = [":git_workspace"],
)

# python3 tools/check_year_agnostic.py --check (CI: the lint job)
# Every tracked line naming a game, its elements or field, or a robot
# repository (REQ-CONTRACT-48). The test runs the script on throwaway git
# repositories (git must be on PATH).
py_test(
    name = "check_year_agnostic_test",
    size = "small",
    srcs = [
        "check_year_agnostic.py",
        "check_year_agnostic_test.py",
    ],
    legacy_create_init = False,
    main = "check_year_agnostic_test.py",
    deps = [":git_workspace"],
)

# bazel run //tools:check_file_sizes -- [--base REV] [--root DIR] [--baseline PATH] [--update-baseline]
# python3 tools/check_file_sizes.py (CI: the lint job)
# Shrink-only thin-header (<= 400), production (<= 1,000), and test (<= 1,500)
# file-size ratchet; baseline in check_file_sizes_baseline.txt only shrinks.
py_binary(
    name = "check_file_sizes",
    srcs = ["check_file_sizes.py"],
    visibility = ["//visibility:public"],
    deps = [":git_workspace"],
)

py_test(
    name = "check_file_sizes_test",
    size = "small",
    srcs = [
        "check_file_sizes.py",
        "check_file_sizes_test.py",
    ],
    legacy_create_init = False,
    main = "check_file_sizes_test.py",
    deps = [":git_workspace"],
)

# Cohesive modules backing tools/trace.py (REQ-DEV-25).
py_library(
    name = "trace_lib",
    srcs = [
        "trace_lib/__init__.py",
        "trace_lib/attach_cpp.py",
        "trace_lib/attach_py.py",
        "trace_lib/attach_ts.py",
        "trace_lib/build_ast.py",
        "trace_lib/catalogue.py",
        "trace_lib/engine.py",
    ],
    deps = [
        ":build_ast_eval",
        ":cpp_lex",
        ":git_workspace",
    ],
)

# python3 tools/trace.py --check (CI: the lint job)
# Every SAFE, CONTRACT and P0 requirement has a tagged test or a cited
# verification; gaps are listed with their TODO item in trace_waivers.txt.
py_test(
    name = "trace_test",
    size = "small",
    srcs = [
        "trace.py",
        "trace_test.py",
    ],
    legacy_create_init = False,
    main = "trace_test.py",
    deps = [":trace_lib"],
)

py_test(
    name = "trace_attachment_test",
    size = "small",
    srcs = ["trace_attachment_test.py"],
    legacy_create_init = False,
    deps = [":trace_lib"],
)

# python3 tools/check_deps_listed.py (CI: the lint job)
# REQ-DEV-34: every bazel_dep in MODULE.bazel has a # rationale comment
# directly above it.
py_test(
    name = "check_deps_listed_test",
    size = "small",
    srcs = [
        "check_deps_listed.py",
        "check_deps_listed_test.py",
    ],
    data = ["//:MODULE.bazel"],
    env = {"MODULE_BAZEL": "$(rootpath //:MODULE.bazel)"},
    legacy_create_init = False,
    main = "check_deps_listed_test.py",
)

# python3 tools/check_gcp_cache_ip.py (CI: the lint job)
# .bazelrc's build:gcp remote cache IP matches scripts/gcp-cicd.env.sh CACHE_IP.
py_test(
    name = "check_gcp_cache_ip_test",
    size = "small",
    srcs = [
        "check_gcp_cache_ip.py",
        "check_gcp_cache_ip_test.py",
    ],
    legacy_create_init = False,
    main = "check_gcp_cache_ip_test.py",
)

# python3 tools/check_wire_byte_order.py (CI: the lint job)
# REQ-CONTRACT-03: the wire codecs tools/wire_codecs.txt lists write every
# multi-byte field by shifts, never as the host's object representation,
# which no golden vector on a little-endian host can tell apart.
py_test(
    name = "check_wire_byte_order_test",
    size = "small",
    srcs = [
        "check_wire_byte_order.py",
        "check_wire_byte_order_test.py",
        # Its notion of a test source.
        "lint_test_time.py",
    ],
    legacy_create_init = False,
    main = "check_wire_byte_order_test.py",
    deps = [
        ":cpp_lex",
        ":test_time_lib",
    ],
)

# flatc (the binary Bazel resolves, which must be MODULE.bazel's bazel_dep
# version) and the runtimes its bindings run on: the Python pin equals it,
# and Studio's npm flatbuffers equals it or the recorded pair.
py_test(
    name = "flatbuffers_versions_test",
    size = "small",
    srcs = ["flatbuffers_versions_test.py"],
    data = [
        "//:MODULE.bazel",
        "//studio:package.json",
        "//studio:pnpm-lock.yaml",
        "//talOS/python:requirements.txt",
        "//third_party:flatc",
    ],
    env = {
        "FLATC": "$(rootpath //third_party:flatc)",
        "MODULE_BAZEL": "$(rootpath //:MODULE.bazel)",
        "PYTHON_REQUIREMENTS": "$(rootpath //talOS/python:requirements.txt)",
        "STUDIO_PACKAGE_JSON": "$(rootpath //studio:package.json)",
        "STUDIO_PNPM_LOCK": "$(rootpath //studio:pnpm-lock.yaml)",
    },
    legacy_create_init = False,
)

# bazel run //tools:data_flow_sizes
# Prints the pinned sizes (frames, payloads, device caps,
# shared-memory slots, log records, telemetry budgets) as `name value`, from
# the headers that define and assert them.
cc_binary(
    name = "data_flow_sizes",
    srcs = ["data_flow_sizes.cc"],
    deps = [
        "//talOS/bridge:messages",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_rings",
        "//talOS/introspection:registry",
        "//talOS/msgs:geometry",
        "//talOS/protocol",
        "//talOS/rtms",
        "//talOS/telemetry:wire",
    ],
)

# REQ-DEV-35: direct C++ assertions on every wire frame, headroom, config,
# DriverStation, RTMS slot/ring, live registry, dispatch log, and telemetry
# page/burst size and budget constant from the defining headers.
cc_test(
    name = "data_flow_sizes_test",
    size = "small",
    srcs = ["data_flow_sizes_test.cc"],
    deps = [
        "//talOS/bridge:messages",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_rings",
        "//talOS/introspection:registry",
        "//talOS/msgs:geometry",
        "//talOS/protocol",
        "//talOS/rtms",
        "//talOS/telemetry:wire",
        "@googletest//:gtest_main",
    ],
)

# Cohesive modules backing tools/check_commissioning.py (REQ-DEV-25, REQ-DEV-33).
py_library(
    name = "commissioning_lib",
    srcs = [
        "commissioning/__init__.py",
        "commissioning/evaluator.py",
        "commissioning/git_stream.py",
        "commissioning/reach.py",
        "commissioning/toml_guard.py",
    ],
)

# python3 tools/check_commissioning.py --base <rev> (CI: the lint job)
# AGENTS.md#hard-boundaries (REQ-DEV-33): no commit since the merge base sets `commissioned = true` or
# changes a CAN id in a robot or bench config without the person's
# `Commissioned-By: <name>` trailer.
# A robot repository runs the same check on its own history with
# `bazel run @talos//tools:check_commissioning -- --base origin/main`
# (examples/robot_repo/prepush.sh), from the workspace bazel ran in.
py_binary(
    name = "check_commissioning",
    srcs = ["check_commissioning.py"],
    deps = [":commissioning_lib"],
)

# Fast-lane unit tests (no git subprocesses) for REQ-DEV-33.
py_test(
    name = "check_commissioning_unit_test",
    size = "small",
    srcs = [
        "check_commissioning.py",
        "check_commissioning_unit_test.py",
    ],
    legacy_create_init = False,
    main = "check_commissioning_unit_test.py",
    deps = [":commissioning_lib"],
)

# Over 5 s on 3-vCPU macOS CI (14.0 s after batched git reads; ~2 s on Linux),
# integration lane: spawns real git subprocesses (init, add, commit,
# diff-tree, merge) on scratch repositories.
py_test(
    name = "check_commissioning_test",
    size = "small",
    srcs = [
        "check_commissioning.py",
        "check_commissioning_test.py",
    ],
    legacy_create_init = False,
    main = "check_commissioning_test.py",
    tags = ["integration"],
    deps = [
        ":commissioning_lib",
        ":test_support",
    ],
)

# python3 tools/slow_tests.py [--threshold 5] [--check] (local profiling)
# Lists the tests over a time budget, slowest first, from bazel-testlogs or
# a build event file; --check fails on a lane budget.
py_test(
    name = "slow_tests_test",
    size = "small",
    srcs = [
        "slow_tests.py",
        "slow_tests_test.py",
    ],
    legacy_create_init = False,
    main = "slow_tests_test.py",
    deps = [":bazel_query"],
)

# tools/prepush.sh [--ref C] [--keep] [--full] [--skip-studio]
# AGENTS.md pre-push checks on a clean,
# read-only worktree of the commit; tools/make_sources_read_only.py is CI's
# read-only step, and tools/check_host_includes.py runs after the build. The
# test runs it with a stub bazel against a throwaway repository.
# Over 5 s: spawns temporary git repositories and full prepush.sh worktree
# checks (sharded across 4 actions to stay well under the 60 s small timeout
# on 3-vCPU macOS CI); integration lane.
py_test(
    name = "prepush_test",
    size = "small",
    srcs = ["prepush_test.py"],
    data = [
        "check_commissioning.py",
        "check_copy_lock.sh",
        "check_host_includes.py",
        "check_robot_repository.sh",
        "ci_changes.py",
        "commissioning/__init__.py",
        "commissioning/evaluator.py",
        "commissioning/git_stream.py",
        "commissioning/reach.py",
        "commissioning/toml_guard.py",
        "make_sources_read_only.py",
        "prepush.sh",
        "prepush_robot_repository.sh",
    ],
    legacy_create_init = False,
    shard_count = 4,
    tags = ["integration"],
    deps = [
        ":sharded_test_loader",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# python3 tools/make_sources_read_only.py (CI's read-only source step,
# tools/prepush.sh's read-only step) clears the write bits of every tracked
# file. The test runs it in a throwaway repository.
py_test(
    name = "make_sources_read_only_test",
    size = "small",
    srcs = ["make_sources_read_only_test.py"],
    data = ["make_sources_read_only.py"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# tools/sanitizer_lane.sh asan|tsan [BAZEL_FLAG...] (CI's sanitizer jobs,
# tools/prepush.sh --full) runs the instrumented suite. The test runs it with
# a stub bazel.
py_test(
    name = "sanitizer_lane_test",
    size = "small",
    srcs = ["sanitizer_lane_test.py"],
    data = ["sanitizer_lane.sh"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# tools/source_lints.sh [--base REV] (CI's lint job, tools/prepush.sh's
# source-lints step) runs the lints that need no Bazel. The test runs it, with
# the real lints, against a throwaway repository that breaks one at a time.
# Over 5 s: runs the script (eleven lint processes) and git in a temporary
# repository for each of about a dozen cases; integration lane.
py_test(
    name = "source_lints_test",
    size = "small",
    srcs = ["source_lints_test.py"],
    data = [
        "bazel_query.py",
        "build_ast_eval.py",
        "check_commissioning.py",
        "check_deps_listed.py",
        "check_file_sizes.py",
        "check_file_sizes_baseline.txt",
        "check_gcp_cache_ip.py",
        "check_layers.py",
        "check_links.py",
        "check_node_matrix.py",
        "check_testing_rules.py",
        "check_todo_citations.py",
        "check_wire_byte_order.py",
        "check_year_agnostic.py",
        "commissioning/__init__.py",
        "commissioning/evaluator.py",
        "commissioning/git_stream.py",
        "commissioning/reach.py",
        "commissioning/toml_guard.py",
        "cpp_lex.py",
        "git_workspace.py",
        "layers/__init__.py",
        "layers/bazel_checks.py",
        "layers/cpp_scan.py",
        "layers/mujoco.py",
        "layers/policy.py",
        "layers/public_deps.py",
        "layers/python_objects.py",
        "layers/python_scan.py",
        "layers/starlark.py",
        "lint_test_time.py",
        "node_matrix/__init__.py",
        "node_matrix/common.py",
        "node_matrix/cpp_cases.py",
        "node_matrix/cpp_parse.py",
        "node_matrix/discovery.py",
        "node_matrix/matrix.py",
        "node_matrix/py_analysis.py",
        "source_lints.sh",
        "test_time/__init__.py",
        "test_time/build_graph.py",
        "test_time/engine.py",
        "test_time/lex.py",
        "test_time/scanner.py",
        "testing_rules/__init__.py",
        "testing_rules/build_rules.py",
        "testing_rules/common.py",
        "testing_rules/pid_names.py",
        "testing_rules/pid_ports.py",
        "testing_rules/starlark.py",
        "testing_rules/tautologies.py",
        "trace.py",
        "trace_lib/__init__.py",
        "trace_lib/attach_cpp.py",
        "trace_lib/attach_py.py",
        "trace_lib/attach_ts.py",
        "trace_lib/build_ast.py",
        "trace_lib/catalogue.py",
        "trace_lib/engine.py",
    ],
    legacy_create_init = False,
    shard_count = 4,
    tags = ["integration"],
    deps = [
        ":sharded_test_loader",
        "@rules_python//python/runfiles",
    ],
)

# tools/check_robot_repository.sh PATH [BAZEL_FLAG...] (tools/prepush.sh,
# when TALOS_ROBOT_REPOSITORY is set) builds and tests a copy of a robot
# repository's committed tree against this talOS checkout. The test runs it
# with a stub bazel against a throwaway repository.
py_test(
    name = "check_robot_repository_test",
    size = "small",
    srcs = ["check_robot_repository_test.py"],
    data = [
        "check_copy_lock.sh",
        "check_robot_repository.sh",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# REQ-DEV-29: talOS fetches patched toml++ through a module-visible
# http_archive (not a root-only override), dependent repositories
# (examples/robot_repo, examples/wrist_repo, and standalone scaffolds) carry
# no override or patch file for it, and CI/prepush run
# @talos//talOS/configuration:config_fuzz_test in both dependents. Reads
# source-tree files (.bazelignore hides examples/*_repo from Bazel labels),
# so it is never cached (`external`); well under a second.
py_test(
    name = "dependent_toml_test",
    size = "small",
    srcs = [
        "dependent_toml_test.py",
        "new_subsystem.py",
    ],
    legacy_create_init = False,
    main = "dependent_toml_test.py",
    tags = ["external"],
    deps = [
        ":scaffold_lib",
        ":sync_manifest_lib",
    ],
)

# tools/prepush.sh sources prepush_robot_repository.sh for whether its
# robot-repository step runs, is skipped or fails (TALOS_ROBOT_REPOSITORY).
py_test(
    name = "prepush_robot_repository_test",
    size = "small",
    srcs = ["prepush_robot_repository_test.py"],
    data = ["prepush_robot_repository.sh"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# python3 tools/check_host_includes.py DIR (CI's Linux job and tools/prepush.sh, after the build)
# No compile read a header from the host's include tree but the C library's,
# the kernel's and the C++ standard library's.
py_test(
    name = "check_host_includes_test",
    size = "small",
    srcs = [
        "check_host_includes.py",
        "check_host_includes_test.py",
    ],
    legacy_create_init = False,
    main = "check_host_includes_test.py",
)

# python3 tools/run_clang_tidy.py BASE (CI and tools/tidy.sh)
# Selects changed C++ sources and includer TUs for changed headers, falling
# back to test TUs when no production TU includes a changed header.
py_test(
    name = "run_clang_tidy_test",
    size = "small",
    srcs = [
        "run_clang_tidy.py",
        "run_clang_tidy_test.py",
    ],
    legacy_create_init = False,
    main = "run_clang_tidy_test.py",
)

# The tracked first-party headers .clang-tidy's HeaderFilterRegex
# does not match (clang-tidy reports nothing in them) are exactly a baseline.
# Reads .clang-tidy and `git ls-files` from the source tree beside this file,
# which are not Bazel inputs, so it is never cached (`external`).
py_test(
    name = "run_clang_tidy_header_filter_test",
    size = "small",
    srcs = [
        "run_clang_tidy.py",
        "run_clang_tidy_header_filter_test.py",
    ],
    legacy_create_init = False,
    main = "run_clang_tidy_header_filter_test.py",
    tags = ["external"],
)

# tools/tidy.sh (CI's clang-tidy selection locally, with Linux x86_64 GCC 14
# libstdc++ fallback when clang 18 cannot parse the host standard library).
py_test(
    name = "tidy_test",
    size = "small",
    srcs = ["tidy_test.py"],
    data = [
        "clang18.sh",
        "run_clang_tidy.py",
        "tidy.sh",
    ],
    legacy_create_init = False,
    shard_count = 2,
    deps = [
        ":sharded_test_loader",
        "@rules_python//python/runfiles",
    ],
)

# python3 tools/ci_changes.py (.github/workflows/continuous-integration.yaml)
# Fail-closed PR path classifier for CI jobs (REQ-DEV-52), held to
# tools/prepush.sh's path lists and the workflow's skip guards,
# buildifier/clang-format globs, and CI gate.
py_test(
    name = "ci_changes_test",
    size = "small",
    srcs = [
        "ci_changes.py",
        "ci_changes_test.py",
    ],
    data = [
        "prepush.sh",
        "setup.py",
        "//:.github/actions/gcp-spot-run/action.yml",
        "//:.github/workflows/ci-cd.yml",
        "//:.github/workflows/code-proofs.yaml",
        "//:.github/workflows/continuous-integration.yaml",
        "//:.github/workflows/nightly.yaml",
        "//:.github/workflows/retry-unacquired.yaml",
        "//:.github/workflows/soak.yaml",
    ],
    legacy_create_init = False,
    main = "ci_changes_test.py",
    deps = ["@rules_python//python/runfiles"],
)

# python3 tools/retry_unacquired.py (.github/workflows/retry-unacquired.yaml)
# Fail-closed retry decider for unacquired hosted macOS runners.
py_test(
    name = "retry_unacquired_test",
    size = "small",
    srcs = [
        "retry_unacquired.py",
        "retry_unacquired_test.py",
    ],
    legacy_create_init = False,
    main = "retry_unacquired_test.py",
)

# python3 tools/check_runfiles_collisions.py (CI: the Linux and macOS jobs, after the build)
# Fails on empty/real runfiles collisions, generated _main/**/__init__.py, or
# zero manifests found.
py_test(
    name = "check_runfiles_collisions_test",
    size = "small",
    srcs = [
        "check_runfiles_collisions.py",
        "check_runfiles_collisions_test.py",
    ],
    legacy_create_init = False,
    main = "check_runfiles_collisions_test.py",
)

# Standalone Python 3.9 stdlib helper paired with tools/deploy.sh.
py_library(
    name = "deploy_helper_lib",
    srcs = ["deploy_helper.py"],
)

py_library(
    name = "deploy_vision_sign_lib",
    srcs = ["deploy_vision_sign.py"],
)

py_test(
    name = "deploy_vision_sign_test",
    size = "small",
    srcs = ["deploy_vision_sign_test.py"],
    data = [
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
    ],
    legacy_create_init = False,
    deps = [
        ":deploy_vision_sign_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# Direct unit tests for tools/deploy_helper.py subcommands and tools/deploy.sh
# missing-helper fail-closed guard (REQ-OPS-47, REQ-OPS-48, REQ-OPS-50,
# REQ-OPS-53, REQ-OPS-56).
py_test(
    name = "deploy_helper_test",
    size = "small",
    srcs = ["deploy_helper_test.py"],
    data = [
        "deploy.sh",
        "deploy_helper.py",
    ],
    legacy_create_init = False,
    deps = [
        ":deploy_helper_lib",
        "@rules_python//python/runfiles",
    ],
)

# tools/deploy.sh argument validation, prefix checks, and rollback safety
# (REQ-OPS-50, REQ-OPS-54) with stub bundles, and install's refusal of a
# manifest the real launcher refuses (REQ-OPS-47, REQ-OPS-50).
py_test(
    name = "deploy_test",
    size = "small",
    srcs = ["deploy_test.py"],
    data = [
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
        "//talOS/launcher",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# tools/setup.py --check (REQ-DEV-12): syntax check and component detection
# (passing, missing, wrong-version, --no-studio/--no-lint/--no-cli) with a
# stubbed PATH so nothing installs or depends on host tools.
py_test(
    name = "setup_test",
    size = "small",
    srcs = ["setup_test.py"],
    data = [
        "clang18.sh",
        "setup.py",
        "setup_win.py",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Cohesive Python 3.9 stdlib modules backing tools/remote_agent.py (REQ-OPS-56).
py_library(
    name = "remote_agent_lib",
    srcs = [
        "remote_agent.py",
        "remote_agent_lib/__init__.py",
        "remote_agent_lib/common.py",
        "remote_agent_lib/host.py",
        "remote_agent_lib/items.py",
        "remote_agent_lib/lifecycle.py",
        "remote_agent_lib/network_tx.py",
        "remote_agent_lib/parsers.py",
        "remote_agent_lib/runtime.py",
    ],
)

# Cohesive modules backing tools/robot.py (REQ-OPS-56).
py_library(
    name = "robot_cli_lib",
    srcs = [
        "robot_cli/__init__.py",
        "robot_cli/askpass.py",
        "robot_cli/auto.py",
        "robot_cli/config.py",
        "robot_cli/controls.py",
        "robot_cli/deploy.py",
        "robot_cli/deploy_ui.py",
        "robot_cli/diagnose.py",
        "robot_cli/discovery.py",
        "robot_cli/lint.py",
        "robot_cli/ops.py",
        "robot_cli/prepush.py",
        "robot_cli/provision.py",
        "robot_cli/systemcore.py",
        "robot_cli/systemcore_health.py",
        "robot_cli/transport.py",
        "robot_cli/web_prebuilt.py",
        "robot_cli/workspace.py",
        "setup.py",
    ],
    deps = [
        ":remote_agent_lib",
        "@rules_python//python/runfiles",
    ],
)

# Prebuilt Studio and Theia web bundle fetcher unit tests (REQ-OPS-56).
py_test(
    name = "web_prebuilt_test",
    size = "small",
    srcs = ["robot_cli/web_prebuilt_test.py"],
    data = [
        "//studio/bridge:webroot_stamp.py",
    ],
    legacy_create_init = False,
    main = "robot_cli/web_prebuilt_test.py",
    deps = [
        ":robot_cli_lib",
        "@rules_python//python/runfiles",
    ],
)

# Universal talOS robot provisioning, deployment, and operations front door
# (REQ-OPS-56). Invoked from any robot repository via `robot <goal>` or
# `bazel run @talos//tools:robot -- <goal>`.
py_binary(
    name = "robot",
    srcs = ["robot.py"],
    data = [
        "clang18.sh",
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
        "setup.py",
        "//talOS/launcher:log_dump",
        "//talOS/launcher:session_report",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
        "@rules_python//python/runfiles",
    ],
)

# tools/remote_agent.py and tools/deploy.sh boot-check --json (REQ-OPS-56):
# Python 3.9 AST syntax gate, standalone payload assembly, captured macOS M4
# parser fixtures, transactional static Ethernet, Wi-Fi SSH self-lockout guard,
# Linux report-only table, 3-way enabled-robot safety gate, verify-session,
# isolated-mode (-I) hijack protection, and clean.
py_test(
    name = "remote_agent_test",
    size = "small",
    srcs = ["remote_agent_test.py"],
    data = [
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
        "remote_agent.py",
    ],
    legacy_create_init = False,
    main = "remote_agent_test.py",
    shard_count = 2,
    deps = [
        ":remote_agent_lib",
        ":sharded_test_loader",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# tools/robot.py (REQ-OPS-56): deploy.toml resolution/refusals, RoboRIO
# -Pcompanion/-PteamNumber derivation, Stage 0 CLT preflight, ControlMaster
# cleanup, remote-build/push modes, safety gating, isolated-mode (-I) hijack
# protection, rollback, status, logs, fetch, and clean.
py_test(
    name = "robot_test",
    size = "small",
    srcs = [
        "robot.py",
        "robot_test.py",
    ],
    data = [
        "clang18.sh",
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
        "remote_agent.py",
        "robot.py",
        "setup.py",
        "//studio/bridge:webroot_stamp.py",
    ],
    legacy_create_init = False,
    main = "robot_test.py",
    shard_count = 7,
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
        ":sharded_test_loader",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# tools/robot.py pretty terminal UI and SystemCore health formatting tests (REQ-OPS-56).
py_test(
    name = "robot_deploy_ui_test",
    size = "small",
    srcs = ["robot_deploy_ui_test.py"],
    legacy_create_init = False,
    main = "robot_deploy_ui_test.py",
    deps = [
        ":robot_cli_lib",
    ],
)

# Zero-dep pyproject PEP 517 backend, talos-ssh-askpass, robot lint, and robot prepush (REQ-OPS-56, REQ-DEV-33).
py_test(
    name = "robot_cli_pkg_test",
    size = "small",
    srcs = [
        "_pep517.py",
        "robot.py",
        "robot_cli_pkg_test.py",
    ],
    legacy_create_init = False,
    main = "robot_cli_pkg_test.py",
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
    ],
)

# tools/robot.py universal SystemCore + multi-host companion tests (REQ-OPS-56):
# platform/companion deploy.toml, --config=systemcore cross-compile push,
# SystemCore remote-agent probes, Windows SSH options, and tar-over-SSH upload.
py_test(
    name = "robot_systemcore_test",
    size = "small",
    srcs = [
        "robot.py",
        "robot_systemcore_test.py",
    ],
    data = [
        "remote_agent.py",
        "robot.py",
    ],
    legacy_create_init = False,
    main = "robot_systemcore_test.py",
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# tools/robot.py `auto` verb tests (REQ-OPS-56): workspace/config/demo mode
# resolution, port bounds, cross-platform macOS/Linux/Windows app-browser
# discovery, listening-line readiness gating, and clean Ctrl+C shutdown.
py_test(
    name = "robot_auto_test",
    size = "small",
    srcs = [
        "robot.py",
        "robot_auto_test.py",
    ],
    data = [
        "robot.py",
    ],
    legacy_create_init = False,
    main = "robot_auto_test.py",
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
        ":test_support",
        "@rules_python//python/runfiles",
    ],
)

# tools/robot.py pit-triage verbs (logs --node/--tail/--session, fetch
# --latest/--last, diagnose) tests (REQ-OPS-56).
py_test(
    name = "robot_pit_test",
    size = "small",
    srcs = [
        "robot.py",
        "robot_pit_test.py",
    ],
    data = [
        "clang18.sh",
        "deploy.sh",
        "deploy_helper.py",
        "deploy_vision_sign.py",
        "remote_agent.py",
        "robot.py",
        "setup.py",
    ],
    legacy_create_init = False,
    main = "robot_pit_test.py",
    shard_count = 3,
    deps = [
        ":remote_agent_lib",
        ":robot_cli_lib",
        ":sharded_test_loader",
        "@rules_python//python/runfiles",
    ],
)

# scripts/gcp-spot-run.sh and GCP Spot CI workflows: verifies git bundle
# transport (detached HEAD, shallow clones, submodules), multi-zone/quota
# retry, guaranteed VM cleanup, artifact retrieval, and fork-PR guards.
py_test(
    name = "gcp_spot_run_test",
    size = "small",
    srcs = ["gcp_spot_run_test.py"],
    data = [
        "//:.github/actions/gcp-spot-run/action.yml",
        "//:.github/workflows/ci-cd.yml",
        "//:.github/workflows/continuous-integration.yaml",
        "//:.github/workflows/nightly.yaml",
        "//:.github/workflows/soak.yaml",
        "//:scripts/gcp-cicd.env.sh",
        "//:scripts/gcp-spot-run.sh",
        "//talOS/build/toolchains/systemcore:versions.bzl",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# scripts/setup-gcp-wif.sh against a stubbed gcloud: a rerun that would drop
# a repository the live provider admits is refused unless given --narrow.
py_test(
    name = "setup_gcp_wif_test",
    size = "small",
    srcs = ["setup_gcp_wif_test.py"],
    data = [
        "//:scripts/gcp-cicd.env.sh",
        "//:scripts/setup-gcp-wif.sh",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Shell scripts in tools/ and sim.sh must install terminating-signal traps
# (INT, TERM, HUP, QUIT) before EXIT so bash does not record its terminating
# handler as the signal's original disposition in forked copies.
py_test(
    name = "shell_trap_order_test",
    size = "small",
    srcs = ["shell_trap_order_test.py"],
    data = glob(["*.sh"]) + ["//:sim.sh"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Reusable MODULE.bazel, .bazelrc/.bazelversion, and submodule gitlink pin
# checks for robot repositories depending on @talos (REQ-DEV-30).
py_library(
    name = "robot_pin_lib",
    srcs = ["robot_pin_lib.py"],
    data = ["workspace_status.py"],
    visibility = ["//visibility:public"],
    deps = ["@rules_python//python/runfiles"],
)

py_test(
    name = "robot_pin_lib_test",
    size = "small",
    srcs = ["robot_pin_lib_test.py"],
    legacy_create_init = False,
    deps = [":robot_pin_lib"],
)
