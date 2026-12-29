load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
load(":config_source_test.bzl", "config_source_test")
load(
    ":contract.bzl",
    "TALOS_TOPIC_ABBREVIATIONS",
    "TALOS_TOPIC_DIRECTION_SUFFIXES",
    "TALOS_TOPIC_ROLES",
    "talos_sim",
    "talos_sim_test",
    "talos_topic_problem",
)
load(":hosted_framework_test.bzl", "hosted_framework_test")
load(":link_refusal_test.bzl", "link_refusal_test")

exports_files([
    "bundle.bzl",
    "contract.bzl",
    "messages.bzl",
    "mujoco.bzl",
    "node.bzl",
    "sim.bzl",
    # The step talos_graph_test and talos_sim run on a generated directory
    # in their data.
    "config_directory_check.py",
    "config_directory_check.sh",
    # The runner talos_graph_test and talos_sim run.
    "launcher_runner.py",
    # The wrapper talos_field_glb_parity_test runs.
    "run_field_glb_parity_test.py",
    # The sanitizer-preload wrapper shared by Python ctypes tests.
    "py_sanitizer_wrapper.py",
    # The check talos_sim_test runs.
    "sim_check.py",
])

# Preloads ASan/TSan runtimes before Python ctypes loads instrumented C++ libs.
py_library(
    name = "py_sanitizer_wrapper",
    srcs = ["py_sanitizer_wrapper.py"],
    imports = ["."],
    visibility = ["//visibility:public"],
)

# unit (REQ-DEV-46): ELF DT_NEEDED sanitizer detection, ASAN_OPTIONS merging,
# and once-per-process preload re-exec logic.
py_test(
    name = "py_sanitizer_wrapper_test",
    size = "small",
    srcs = ["py_sanitizer_wrapper_test.py"],
    legacy_create_init = False,
    deps = [":py_sanitizer_wrapper"],
)

# Free wildcard UDP port pair selection for test and tool launches.
py_library(
    name = "udp_ports",
    srcs = ["udp_ports.py"],
    visibility = ["//visibility:public"],
)

# Reusable smoke-test library for installed talos_bundle targets: deploy.sh
# install, enable-boot --dry-run, graph.json/config_sha256, lazy native wheel
# imports, single Python interpreter dedup, and Studio /drive loopback check.
py_library(
    name = "bundle_smoke_test",
    srcs = ["bundle_smoke_test.py"],
    data = [
        "//tools:deploy.sh",
        "//tools:deploy_helper.py",
        "//tools:deploy_vision_sign.py",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":udp_ports",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "bundle_smoke_test_test",
    size = "small",
    srcs = ["bundle_smoke_test_test.py"],
    legacy_create_init = False,
    deps = [":bundle_smoke_test"],
)

# unit (REQ-SAFE-49): launcher_runner local-sim workspace resolution and
# symlink confinement.
py_test(
    name = "launcher_runner_test",
    size = "small",
    srcs = ["launcher_runner_test.py"],
    data = ["launcher_runner.py"],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# unit: UDP port helpers pick two distinct free
# 0.0.0.0 ports below the OS ephemeral range and reject ports held on
# non-loopback addresses.
py_test(
    name = "udp_ports_test",
    size = "small",
    srcs = [
        "sim_check.py",
        "udp_ports_test.py",
    ],
    legacy_create_init = False,
    deps = [
        ":udp_ports",
        "@rules_python//python/runfiles",
    ],
)

# Unlinks the test namespace's live registry after talos_sim_test's session
# (sim_check.py).
cc_binary(
    name = "registry_unlink",
    srcs = ["registry_unlink.cc"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
    ],
)

# integration (REQ-DEV-30): a launch still running at its bound leaves no
# process of its session, in its process group or another.
py_test(
    name = "sim_check_hang_test",
    size = "small",
    srcs = [
        "sim_check.py",
        "sim_check_hang_test.py",
    ],
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# The session sim_check_no_state_test judges: telemetry beside the bridge
# and a simulator that sends its State to the wrong port.
talos_sim(
    name = "no_state_sim",
    testonly = True,
    config = "//talOS/build/testdata/sim_check:robot.toml",
    data = ["//talOS/build/testdata/sim_check:sim_gateway"],
    nodes = ["//talOS/telemetry:node"],
)

# e2e (REQ-DEV-30): sim_check fails a session whose bridge never received a
# State, naming the controller link, where every member ran once and
# exited 0.
py_test(
    name = "sim_check_no_state_test",
    size = "medium",
    timeout = "short",
    srcs = [
        "sim_check.py",
        "sim_check_no_state_test.py",
    ],
    data = [
        ":no_state_sim",
        ":registry_unlink",
        "//talOS/launcher:log_dump",
        "//talOS/launcher:session_report",
    ],
    env = {
        "LOG_DUMP": "$(rlocationpath //talOS/launcher:log_dump)",
        "REGISTRY_UNLINK": "$(rlocationpath :registry_unlink)",
        "SIM": "$(rlocationpath :no_state_sim)",
    },
    legacy_create_init = False,
    # Spawns an instrumented launcher and members (each spawn is two fork()s
    # plus exec); under macOS TSan one fork costs ~120 ms and an empty main
    # ~194 ms of kernel CPU (vs 0.5/2 ms plain), so on a 3-vCPU hosted runner
    # session start-up overruns the 14 s ready bound (TODO.md CI-13). The
    # Linux sanitizer legs still run this test.
    tags = [
        "e2e",
        "no_macos_sanitizer",
    ],
    deps = ["@rules_python//python/runfiles"],
)

# The session sim_check_studio_pass_test judges: telemetry, the hardware
# bridge, sim_gateway, and the testdata studio_bridge stub.
talos_sim(
    name = "studio_sim",
    testonly = True,
    config = "//talOS/build/testdata/sim_check:studio_robot.toml",
    data = [
        "//talOS/build/testdata/sim_check:studio_bridge",
        "//talOS/simulation:sim_gateway",
    ],
    nodes = ["//talOS/telemetry:node"],
)

# e2e (REQ-DEV-30, REQ-OPS-30, REQ-OPS-34): talos_sim_test(studio = True)
# passes when studio_bridge is present, binds an ephemeral HTTP port, settles,
# and exits cleanly on SIGINT.
talos_sim_test(
    name = "sim_check_studio_pass_test",
    sim = ":studio_sim",
    studio = True,
    # Same macOS TSan fork/exec overhead as sim_check_no_state_test (CI-13).
    tags = ["no_macos_sanitizer"],
)

# Same config without studio_bridge in runfiles: the launcher drops the
# unanswered bridge from the roster and manifest (DropUnansweredStudioBridge),
# which sim_check_studio_test proves sim_check(studio=True) catches.
talos_sim(
    name = "missing_studio_sim",
    testonly = True,
    config = "//talOS/build/testdata/sim_check:studio_robot.toml",
    data = ["//talOS/simulation:sim_gateway"],
    nodes = ["//talOS/telemetry:node"],
)

# e2e (REQ-DEV-30, REQ-OPS-30, REQ-OPS-34): sim_check(studio=True) fails
# cleanly without hanging when studio_bridge is missing from the session
# manifest, and judge(studio=True) rejects missing/bad http_port, restarts,
# recorder_failed, and nonzero exit/signal; judge() rejects a member that
# ran twice or never or exited nonzero, a session stopped before start, and
# one whose bridge received no State.
py_test(
    name = "sim_check_studio_test",
    size = "medium",
    timeout = "short",
    srcs = [
        "sim_check.py",
        "sim_check_studio_test.py",
    ],
    data = [
        ":missing_studio_sim",
        ":registry_unlink",
        "//talOS/launcher:log_dump",
        "//talOS/launcher:session_report",
    ],
    env = {
        "LOG_DUMP": "$(rlocationpath //talOS/launcher:log_dump)",
        "MISSING_STUDIO_SIM": "$(rlocationpath :missing_studio_sim)",
        "REGISTRY_UNLINK": "$(rlocationpath :registry_unlink)",
    },
    legacy_create_init = False,
    # Same macOS TSan fork/exec overhead as sim_check_no_state_test (CI-13).
    tags = [
        "e2e",
        "no_macos_sanitizer",
    ],
    deps = ["@rules_python//python/runfiles"],
)

# Fail-closed ELF inspection and unused libpython stripping for bundle_builder.
py_library(
    name = "bundle_elf",
    srcs = ["bundle_elf.py"],
    visibility = ["//visibility:private"],
)

# talos_bundle's assembly step, run in the exec configuration's hermetic
# Python.
py_binary(
    name = "bundle_builder",
    srcs = ["bundle_builder.py"],
    visibility = ["//visibility:public"],
    deps = [":bundle_elf"],
)

py_library(
    name = "bundle_builder_test_support",
    testonly = True,
    srcs = ["bundle_builder_test_support.py"],
    visibility = ["//visibility:private"],
    deps = ["@rules_python//python/runfiles"],
)

# Integration lane: executes bundle_builder.py, workspace_status.sh,
# deploy.sh, and real git subprocesses across temporary repositories.
py_test(
    name = "bundle_builder_test",
    size = "small",
    srcs = ["bundle_builder_test.py"],
    data = [
        "bundle_builder.py",
        "bundle_elf.py",
        "launcher_runner.py",
        "//tools:deploy.sh",
        "//tools:deploy_helper.py",
        "//tools:deploy_vision_sign.py",
        "//tools:workspace_status.sh",
    ],
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        ":bundle_builder_test_support",
        "@rules_python//python/runfiles",
    ],
)

# Integration lane: executes bundle_builder.py subprocesses across temporary
# directories to verify Python runtime staging, wheel stripping, and ELF
# libpython stripping.
py_test(
    name = "bundle_builder_python_runtime_test",
    size = "small",
    srcs = ["bundle_builder_python_runtime_test.py"],
    data = [
        "bundle_builder.py",
        "bundle_elf.py",
    ],
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        ":bundle_builder_test_support",
        "@rules_python//python/runfiles",
    ],
)

# Integration lane: executes tools/deploy.sh bash subprocesses across temporary
# prefixes to verify install, run, boot-check, logs, fetch, rollback, and prune.
py_test(
    name = "deploy_test",
    size = "small",
    srcs = ["deploy_test.py"],
    data = [
        "//tools:deploy.sh",
        "//tools:deploy_helper.py",
        "//tools:deploy_vision_sign.py",
    ],
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        ":bundle_builder_test_support",
        "@rules_python//python/runfiles",
    ],
)

# unit (REQ-DEV-33): talos_bundle, talos_graph_test and talos_sim refuse at
# analysis, naming the label, a config or config file a rule generated (a
# genrule's robot.toml, a generated subsystem file in config_files, data,
# behind an alias or in the runfiles of a data target, a node or the
# hardware node), and accept source files given directly, through a
# filegroup or in a node's runfiles, and a node's generated files that are
# not configs; a generated directory in a sim's or graph test's runfiles is
# looked into by a build step (config_directory_check.sh) told which target
# brought it.
config_source_test(
    name = "config_source_test",
    accepted = [
        "//talOS/build/testdata/config_source:bundle_sources",
        "//talOS/build/testdata/config_source:graph_node_files",
        "//talOS/build/testdata/config_source:graph_sources",
        "//talOS/build/testdata/config_source:sim_node_files",
        "//talOS/build/testdata/config_source:sim_sources",
        "//talOS/build/testdata/config_source:sim_tree_of_pages",
    ],
    directories_checked = {
        "//talOS/build/testdata/config_source:graph_hardware_node_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:node_with_tree_with_config",
        "//talOS/build/testdata/config_source:graph_node_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:node_with_tree_with_config",
        "//talOS/build/testdata/config_source:graph_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:tree_with_config",
        "//talOS/build/testdata/config_source:sim_hardware_node_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:node_with_tree_with_config",
        "//talOS/build/testdata/config_source:sim_node_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:node_with_tree_with_config",
        "//talOS/build/testdata/config_source:sim_tree_of_pages_config_sources": "talOS/build/testdata/config_source/tree_of_pages, brought by //talOS/build/testdata/config_source:tree_of_pages",
        "//talOS/build/testdata/config_source:sim_tree_with_config_config_sources": "talOS/build/testdata/config_source/tree_with_config, brought by //talOS/build/testdata/config_source:tree_with_config",
    },
    refused = {
        "//talOS/build/testdata/config_source:bundle_generated_config": "config talOS/build/testdata/config_source/generated.toml, made by //talOS/build/testdata/config_source:generated_files",
        "//talOS/build/testdata/config_source:bundle_generated_subsystem": "config file talOS/build/testdata/config_source/generated_subsystem.toml, made by //talOS/build/testdata/config_source:generated_files",
        "//talOS/build/testdata/config_source:graph_generated_config": "config talOS/build/testdata/config_source/generated.toml, made by //talOS/build/testdata/config_source:generated_files",
        "//talOS/build/testdata/config_source:graph_hardware_node_generated_config": "talOS/build/testdata/config_source/generated_subsystem.toml, in the runfiles of //talOS/build/testdata/config_source:node_with_generated_config",
        "//talOS/build/testdata/config_source:graph_node_generated_config": "talOS/build/testdata/config_source/generated_subsystem.toml, in the runfiles of //talOS/build/testdata/config_source:node_with_generated_config",
        "//talOS/build/testdata/config_source:sim_aliased_subsystem": "config file talOS/build/testdata/config_source/generated_subsystem.toml, made by //talOS/build/testdata/config_source:generated_files",
        "//talOS/build/testdata/config_source:sim_carried_subsystem": "talOS/build/testdata/config_source/generated_subsystem.toml, in the runfiles of //talOS/build/testdata/config_source:carrier",
        "//talOS/build/testdata/config_source:sim_hardware_node_generated_config": "talOS/build/testdata/config_source/generated_subsystem.toml, in the runfiles of //talOS/build/testdata/config_source:node_with_generated_config",
        "//talOS/build/testdata/config_source:sim_node_generated_config": "talOS/build/testdata/config_source/generated_subsystem.toml, in the runfiles of //talOS/build/testdata/config_source:node_with_generated_config",
    },
)

# Cross-platform build step run by _talos_config_sources to verify generated
# directories in runfiles contain no uncommitted .toml config files (REQ-DEV-33).
py_binary(
    name = "config_directory_check",
    srcs = ["config_directory_check.py"],
    visibility = ["//visibility:public"],
)

# unit (REQ-DEV-33): the build step of a sim's or graph test's generated
# directory fails, naming the file, on one holding a .toml and passes one of
# pages; Bazel ran it on sim_tree_of_pages' data to build its stamp.
py_test(
    name = "config_directory_check_test",
    size = "small",
    srcs = ["config_directory_check_test.py"],
    data = [
        "config_directory_check.py",
        "//talOS/build/testdata/config_source:sim_tree_of_pages_config_sources",
        "//talOS/build/testdata/config_source:tree_of_pages",
        "//talOS/build/testdata/config_source:tree_with_config",
    ],
    env = {
        "CHECK": "$(rlocationpath config_directory_check.py)",
        "PAGES_STAMP": "$(rlocationpath //talOS/build/testdata/config_source:sim_tree_of_pages_config_sources)",
        "TREE_OF_PAGES": "$(rlocationpath //talOS/build/testdata/config_source:tree_of_pages)",
        "TREE_WITH_CONFIG": "$(rlocationpath //talOS/build/testdata/config_source:tree_with_config)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# unit (REQ-DEV-09): libtalos_node.so exports every library it links, and a
# talos_cc_shared_node listing framework libraries (roots of that library
# and ones it reaches through them) analyses and links each from it, not a
# second copy; a library the framework linked but did not export would fail
# the hosted library's analysis, naming it.
hosted_framework_test(
    name = "hosted_framework_test",
    framework = "//talOS/node_api:libtalos_node.so",
    hosted = "//talOS/build/testdata/hosted_framework:libhosted.so",
)

# unit (REQ-DEV-09): a talos_cc_shared_node calling a function neither it
# nor libtalos_node.so defines fails its own link, naming the function,
# rather than linking and failing only at dlopen. Linux only, as the
# macro's -z defs is: macOS's linker refuses an undefined symbol by
# default.
link_refusal_test(
    name = "link_refusal_test",
    size = "small",
    library = "//talOS/build/testdata/link_refusal:libundefined.so",
    symbol = "talos_link_refusal_undefined",
    target_compatible_with = ["@platforms//os:linux"],
)

# talos_messages' schema step: the field-name lint and the C++/Python
# descriptors, from each schema's .bfbs.
cc_binary(
    name = "descriptor_gen",
    srcs = ["descriptor_gen.cc"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/schema:schema_hash",
        "//talOS/schema:unit_suffix",
        "//talOS/schema:verify",
        "@flatbuffers//:runtime_cc",
    ],
)

# Lint fixtures, compiled as talos_messages compiles schemas: a real copy of
# an include root, with declaration files recorded relative to it.
genrule(
    name = "lint_fixtures",
    srcs = [
        "testdata/lint_test/bad.fbs",
        "testdata/lint_test/good.fbs",
        "testdata/lint_test/included.fbs",
    ],
    outs = [
        "lint_fixtures/bad.bfbs",
        "lint_fixtures/good.bfbs",
        "lint_fixtures/included.bfbs",
    ],
    cmd = "tmp=$$(mktemp -d) && trap 'rm -rf $$tmp' EXIT && " +
          "mkdir $$tmp/lint_test && cp $(SRCS) $$tmp/lint_test && " +
          "$(execpath //third_party:flatc) --binary --schema " +
          "--bfbs-filenames $$tmp -I $$tmp -o $(RULEDIR)/lint_fixtures " +
          "$$tmp/lint_test/bad.fbs $$tmp/lint_test/good.fbs $$tmp/lint_test/included.fbs",
    tools = ["//third_party:flatc"],
    visibility = ["//visibility:private"],
)

py_test(
    name = "descriptor_gen_lint_test",
    size = "small",
    srcs = ["descriptor_gen_lint_test.py"],
    data = [
        "bundle.bzl",
        "contract.bzl",
        "lint_fixtures/bad.bfbs",
        "lint_fixtures/good.bfbs",
        "lint_fixtures/included.bfbs",
        "messages.bzl",
        "node.bzl",
        "sim.bzl",
        "testdata/lint_test/bad.fbs",
        "testdata/lint_test/good.fbs",
        "testdata/lint_test/included.fbs",
        ":descriptor_gen",
        "//tools:sync_manifest",
        "//tools:sync_manifest.bzl",
        "//third_party:flatc",
    ],
    env = {
        "TALOS_CONTRACT_BZL": "$(rlocationpath contract.bzl)",
        "TALOS_DESCRIPTOR_GEN": "$(rlocationpath :descriptor_gen)",
        "TALOS_FLATC": "$(rlocationpath //third_party:flatc)",
        "TALOS_LINT_BAD": "$(rlocationpath lint_fixtures/bad.bfbs)",
        "TALOS_LINT_BAD_FBS": "$(rlocationpath testdata/lint_test/bad.fbs)",
        "TALOS_LINT_GOOD": "$(rlocationpath lint_fixtures/good.bfbs)",
        "TALOS_LINT_GOOD_FBS": "$(rlocationpath testdata/lint_test/good.fbs)",
        "TALOS_LINT_INCLUDED": "$(rlocationpath lint_fixtures/included.bfbs)",
        "TALOS_LINT_INCLUDED_FBS": "$(rlocationpath testdata/lint_test/included.fbs)",
        "TALOS_SYNC_MANIFEST": "$(rlocationpath //tools:sync_manifest)",
        "TALOS_SYNC_MANIFEST_BZL": "$(rlocationpath //tools:sync_manifest.bzl)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# talos_messages checks topic names in Starlark at load time; the grammar's
# authority is naming::CheckTopicName. Each line of the verdicts file is
# `<kind> <entry> <ok|bad> <topic>`: a `name` probe for each name below, and
# probes per role, abbreviation (`<wrong>><right>`) and direction suffix in
# contract.bzl's tables: refused in the owner, first and last qualifier
# positions, and accepted as one `_`-separated word of a longer segment
# (abbreviations) or before another word (suffixes), so the test also sees
# an entry either side adds or drops and a position either side skips.
_GRAMMAR_NAMES = [
    "/hw/state",
    "/hw/state/driver_station",
    "/drivetrain/target/teleop",
    "/talos/telemetry",
    "/a/state/b/c",
    "/odometry2/state",
    "/drivetrain/state/" + "x" * 13,
    "/" + "a" * 24 + "/state",
    "",
    "drivetrain/state",
    "/drivetrain/state/",
    "/drivetrain//state",
    "/odometry",
    "/a/state/b/c/d",
    "/drivetrain/state/" + "x" * 14,
    "/Drivetrain/state",
    "/drive-train/state",
    "/drive.train/state",
    "/2026/state",
    "/drivetrain__x/state",
    "/drivetrain_/state",
    "/drivetrain/pose",
]

_GRAMMAR_PROBES = [("name", "-", topic) for topic in _GRAMMAR_NAMES] + [
    (
        "role",
        role,
        "/hw/" + role,
    )
    for role in TALOS_TOPIC_ROLES
] + [
    (
        "abbreviation",
        wrong + ">" + right,
        "/hw/state/" + wrong,
    )
    for wrong, right in TALOS_TOPIC_ABBREVIATIONS.items()
] + [
    (
        "owner_abbreviation",
        wrong + ">" + right,
        "/" + wrong + "/state",
    )
    for wrong, right in TALOS_TOPIC_ABBREVIATIONS.items()
] + [
    (
        "last_abbreviation",
        wrong + ">" + right,
        "/hw/state/x/" + wrong,
    )
    for wrong, right in TALOS_TOPIC_ABBREVIATIONS.items()
] + [
    (
        "word_abbreviation",
        wrong + ">" + right,
        topic,
    )
    for wrong, right in TALOS_TOPIC_ABBREVIATIONS.items()
    for topic in [
        "/hw/state/x_" + wrong,
        "/hw/state/" + wrong + "_x",
        "/x_" + wrong + "/state",
    ]
] + [
    (
        "suffix",
        suffix,
        "/hw/state/x" + suffix,
    )
    for suffix in TALOS_TOPIC_DIRECTION_SUFFIXES
] + [
    (
        "owner_suffix",
        suffix,
        "/x" + suffix + "/state",
    )
    for suffix in TALOS_TOPIC_DIRECTION_SUFFIXES
] + [
    (
        "last_suffix",
        suffix,
        "/hw/state/x/y" + suffix,
    )
    for suffix in TALOS_TOPIC_DIRECTION_SUFFIXES
] + [
    (
        "inner_suffix",
        suffix,
        "/hw/state/x" + suffix + "_y",
    )
    for suffix in TALOS_TOPIC_DIRECTION_SUFFIXES
]

genrule(
    name = "topic_grammar_verdicts",
    outs = ["topic_grammar_verdicts.txt"],
    cmd = "cat << 'EOF' > $@\n" + "".join([
        "%s %s %s %s\n" % (
            kind,
            entry,
            "bad" if talos_topic_problem(topic) else "ok",
            topic,
        )
        for kind, entry, topic in _GRAMMAR_PROBES
    ]) + "EOF\n",
    visibility = ["//visibility:private"],
)

cc_test(
    name = "topic_grammar_test",
    size = "small",
    srcs = ["topic_grammar_test.cc"],
    data = [":topic_grammar_verdicts.txt"],
    env = {"TALOS_TOPIC_VERDICTS": "$(rootpath :topic_grammar_verdicts.txt)"},
    deps = [
        "//talOS/introspection:names",
        "@googletest//:gtest_main",
    ],
)
