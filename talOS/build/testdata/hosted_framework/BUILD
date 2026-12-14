load("//talOS/build:contract.bzl", "talos_cc_shared_node")

# hosted_framework_test's fixture (//talOS/build); manual, since the test
# only analyses it.
package(default_visibility = ["//talOS/build:__pkg__"])

# A hosted library listing framework libraries libtalos_node.so links: two
# of its roots (rtms, hardware:codecs) and four it links only through them and
# exports through its exports_filter (configuration, events, ipc,
# shared_memory).
talos_cc_shared_node(
    name = "libhosted.so",
    testonly = True,
    srcs = [],
    tags = ["manual"],
    deps = [
        "//talOS/configuration",
        "//talOS/events",
        "//talOS/hardware:codecs",
        "//talOS/ipc",
        "//talOS/memory:shared_memory",
        "//talOS/rtms",
    ],
)
