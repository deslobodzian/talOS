load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("//talOS/build:contract.bzl", "talos_messages")

exports_files(["requirements.txt"])

# `import talos`: Python nodes over the C++ talos::Node and devices layer,
# through //talOS/node_api:libtalos_node.so.
py_library(
    name = "talos",
    srcs = [
        "talos/__init__.py",
        "talos/_abi.py",
        "talos/_dynamic_actions.py",
        "talos/_messages.py",
        "talos/devices.py",
        "talos/params.py",
        "talos/units.py",
    ],
    data = [
        "talos/py.typed",
        "//talOS/node_api:libtalos_node.so",
    ],
    imports = ["."],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/schema:reflection_py",
        "//talOS/schema:talos_schema",
    ],
)

# `talos.testing`: Sim, SimHardware, and shared node-contract test helpers.
py_library(
    name = "testing",
    testonly = True,
    srcs = [
        "talos/contract_suite.py",
        "talos/testing.py",
    ],
    data = ["//talOS/node_api:libtalos_node_testing.so"],
    imports = ["."],
    visibility = ["//visibility:public"],
    deps = [":talos"],
)

# `talos.parity`: one scenario against a node's C++ (talos.cpp_node) and
# Python versions, compared step by step on talos.testing.
py_library(
    name = "parity",
    testonly = True,
    srcs = ["talos/parity.py"],
    imports = ["."],
    visibility = ["//visibility:public"],
    deps = [":testing"],
)

py_test(
    name = "parity_test",
    size = "small",
    srcs = [
        "parity_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath parity_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":parity",
        ":test_messages_py",
    ],
)

# Optional framework teleop node, backed by the same implementation as C++.
py_library(
    name = "teleop",
    srcs = ["talos/teleop.py"],
    data = ["//talOS/teleop:libteleop.so"],
    imports = ["."],
    visibility = ["//visibility:public"],
    deps = [":talos"],
)

# `talos.mechanisms`: the talOS/mechanisms classes, through libtalos_node.
py_library(
    name = "mechanisms",
    srcs = ["talos/mechanisms.py"],
    imports = ["."],
    visibility = ["//visibility:public"],
    deps = [
        ":talos",
        "//talOS/msgs:control_py",
    ],
)

# talos.units: conversions, and the mix-ups it refuses. It is pure Python, but
# importing talos loads the C++ library, so sanitizers need the wrapper.
py_test(
    name = "units_test",
    size = "small",
    srcs = [
        "units_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath units_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [":talos"],
)

py_test(
    name = "params_test",
    size = "small",
    srcs = [
        "params_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath params_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":talos",
        ":testing",
    ],
)

# talos.mechanisms reaches the C++ classes: marshalling, stale and disabled
# paths; behaviour is //talOS/mechanisms' tests.
py_test(
    name = "mechanisms_test",
    size = "small",
    srcs = [
        "mechanisms_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath mechanisms_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":mechanisms",
        ":testing",
        "//talOS/msgs:control_py",
    ],
)

py_test(
    name = "dynamic_action_test",
    size = "small",
    srcs = [
        "dynamic_action_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath dynamic_action_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":testing",
        "//talOS/msgs:control_py",
        "//talOS/msgs:geometry_py",
        "//talOS/schema:test_messages_py",
    ],
)

talos_messages(
    name = "test_messages",
    srcs = ["testdata/talos_test_message.fbs"],
    visibility = ["//talOS/node_api:__pkg__"],
)

py_test(
    name = "node_config_test",
    size = "small",
    srcs = [
        "node_config_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath node_config_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [":testing"],
)

py_library(
    name = "talos_test_support",
    testonly = True,
    srcs = ["talos_test_support.py"],
)

py_test(
    name = "talos_test",
    size = "small",
    srcs = [
        "talos_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    # node_api.cc's static_asserts are the struct layouts the ctypes mirror
    # is checked against.
    data = ["//talOS/node_api:node_api.cc"],
    env = {
        "TALOS_ABI_SOURCE": "$(rlocationpath //talOS/node_api:node_api.cc)",
        "TALOS_PY_TEST_MAIN": "$(rlocationpath talos_test.py)",
    },
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":talos_test_support",
        ":test_messages_py",
        ":testing",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "talos_devices_test",
    size = "small",
    srcs = [
        "talos_devices_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath talos_devices_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":talos_test_support",
        ":test_messages_py",
        ":testing",
    ],
)

py_test(
    name = "talos_targets_test",
    size = "small",
    srcs = [
        "talos_targets_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath talos_targets_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":talos_test_support",
        ":test_messages_py",
        ":testing",
    ],
)

py_test(
    name = "safety_parity_test",
    size = "small",
    srcs = [
        "safety_parity_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath safety_parity_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":mechanisms",
        ":test_messages_py",
        ":testing",
        "//talOS/msgs:control_py",
    ],
)

_TALOS_PY_SRCS = glob(["talos/**/*.py"])

# Read by //tools:check_layers when checking standalone robot repositories.
filegroup(
    name = "talos_py_sources",
    srcs = _TALOS_PY_SRCS,
    visibility = ["//tools:__pkg__"],
)

py_test(
    name = "api_parity_test",
    size = "small",
    srcs = ["api_parity_test.py"],
    data = _TALOS_PY_SRCS + [
        "//talOS/node_api:abi_headers",
        "//talOS/node_api:node_api.h",
    ],
    env = {
        "TALOS_ABI_DEVICES": "$(rlocationpath talos/devices.py)",
        "TALOS_ABI_DYNAMIC_ACTIONS": "$(rlocationpath talos/_dynamic_actions.py)",
        "TALOS_ABI_HEADER": "$(rlocationpath //talOS/node_api:node_api.h)",
        "TALOS_ABI_INIT": "$(rlocationpath talos/__init__.py)",
        "TALOS_ABI_MECHANISMS": "$(rlocationpath talos/mechanisms.py)",
        "TALOS_ABI_PYTHON": "$(rlocationpath talos/_abi.py)",
        "TALOS_PY_SRCS": ":".join(["$(rlocationpath %s)" % s for s in _TALOS_PY_SRCS]),
    },
    # A generated empty talos/__init__.py here would collide with the tracked
    # one in every other test's runfiles (see tools/check_runfiles_collisions.py).
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Prints the flatc C++ bytes of fixed //talOS/schema:test_messages values,
# which messages_test compares the Python codec against.
cc_binary(
    name = "messages_golden",
    testonly = True,
    srcs = ["messages_golden.cc"],
    deps = ["//talOS/schema:test_messages"],
)

# The reflection-driven struct.Struct codec: byte-for-byte against flatc C++
# (nested structs, fixed arrays, enums of two widths, mixed alignment) and
# flatc Python, round trips, and bad-field errors.
py_test(
    name = "messages_test",
    size = "small",
    srcs = [
        "messages_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    data = [":messages_golden"],
    env = {
        "TALOS_MESSAGES_GOLDEN": "$(rlocationpath :messages_golden)",
        "TALOS_PY_TEST_MAIN": "$(rlocationpath messages_test.py)",
    },
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":talos",
        ":test_messages_py",
        "//talOS/msgs:control_py",
        "//talOS/msgs:geometry_py",
        "//talOS/schema:test_messages_py",
        "@pypi//flatbuffers",
        "@rules_python//python/runfiles",
    ],
)

# Fast C++ vs Python differential parity test across all 8 device kinds,
# DriverStation, Target/TargetLane/OperatorArming, StateMachine, session_dir,
# pause/resume, reset_device/reboot, and all 3 talOS/mechanisms classes.
py_test(
    name = "differential_parity_test",
    size = "small",
    srcs = [
        "differential_parity_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    data = ["//talOS/node_api:libdifferential_parity_nodes.so"],
    env = {
        "TALOS_PARITY_NODES_LIB": "$(rlocationpath //talOS/node_api:libdifferential_parity_nodes.so)",
        "TALOS_PY_TEST_MAIN": "$(rlocationpath differential_parity_test.py)",
    },
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":mechanisms",
        ":parity",
        ":test_messages_py",
        "//talOS/msgs:control_py",
        "//talOS/msgs:geometry_py",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "phoenix6_devices_test",
    size = "small",
    srcs = [
        "phoenix6_devices_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath phoenix6_devices_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [":testing"],
)

py_test(
    name = "tuning_test",
    size = "small",
    srcs = [
        "tuning_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath tuning_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [
        ":testing",
        "//talOS/msgs:tuning_py",
    ],
)

py_test(
    name = "fms_and_stubs_test",
    size = "small",
    srcs = [
        "fms_and_stubs_test.py",
        "//talOS/build:py_sanitizer_wrapper.py",
    ],
    env = {"TALOS_PY_TEST_MAIN": "$(rlocationpath fms_and_stubs_test.py)"},
    legacy_create_init = False,
    main = "//talOS/build:py_sanitizer_wrapper.py",
    precompile = "disabled",
    deps = [":testing"],
)
