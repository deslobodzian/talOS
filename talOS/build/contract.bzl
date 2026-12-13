"""Talos contract build rules and macros re-exported from cohesive modules."""

load(":bundle.bzl", _talos_bundle = "talos_bundle")
load(
    ":messages.bzl",
    _TALOS_TOPIC_ABBREVIATIONS = "TALOS_TOPIC_ABBREVIATIONS",
    _TALOS_TOPIC_DIRECTION_SUFFIXES = "TALOS_TOPIC_DIRECTION_SUFFIXES",
    _TALOS_TOPIC_ROLES = "TALOS_TOPIC_ROLES",
    _talos_messages = "talos_messages",
    _talos_topic_problem = "talos_topic_problem",
)
load(
    ":node.bzl",
    _TalosNodeInfo = "TalosNodeInfo",
    _talos_cc_node = "talos_cc_node",
    _talos_cc_shared_node = "talos_cc_shared_node",
    _talos_node = "talos_node",
    _talos_py_node = "talos_py_node",
)
load(
    ":sim.bzl",
    _talos_graph_test = "talos_graph_test",
    _talos_robot = "talos_robot",
    _talos_sim = "talos_sim",
    _talos_sim_test = "talos_sim_test",
)

TALOS_TOPIC_ABBREVIATIONS = _TALOS_TOPIC_ABBREVIATIONS
TALOS_TOPIC_DIRECTION_SUFFIXES = _TALOS_TOPIC_DIRECTION_SUFFIXES
TALOS_TOPIC_ROLES = _TALOS_TOPIC_ROLES
TalosNodeInfo = _TalosNodeInfo
talos_bundle = _talos_bundle
talos_cc_node = _talos_cc_node
talos_cc_shared_node = _talos_cc_shared_node
talos_graph_test = _talos_graph_test
talos_messages = _talos_messages
talos_node = _talos_node
talos_py_node = _talos_py_node
talos_robot = _talos_robot
talos_sim = _talos_sim
talos_sim_test = _talos_sim_test
talos_topic_problem = _talos_topic_problem
