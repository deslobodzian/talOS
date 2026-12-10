load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_messages", "talos_py_node")

# RollerPyTarget / RollerPyState (namespace roller_py) and the roller_py's topics.
# Producers write their own lanes, /roller_py/target/<source>, through
# talos::TargetLane / talos.TargetLane; the roller_py reads them with
# talos::Target, whose policy comes from [robot.targets] and the subsystem's
# [targets].
talos_messages(
    name = "messages",
    srcs = ["roller_py_message.fbs"],
    include_prefix = "roller_py",
    topics = {
        "state": "/roller_py/state",
    },
)

talos_py_node(
    name = "node",
    class_name = "RollerPy",
    main = "roller_py.py",
    node_name = "roller_py",
    deps = [
        ":messages_py",
        "//talOS/python:mechanisms",
    ],
)

py_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.py"],
    data = [
        "roller_py.py",
        "testdata/robot.toml",
    ],
    legacy_create_init = False,
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":messages_py",
        "//talOS/python:mechanisms",
        "//talOS/python:testing",
    ],
)

# Golden copy of //tools:new_subsystem output; only this target is not generated.
filegroup(
    name = "golden",
    srcs = glob(["**"]),
    visibility = ["//tools:__pkg__"],
)
