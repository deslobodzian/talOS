load("@rules_python//python:defs.bzl", "py_binary")

package(default_visibility = ["//visibility:public"])

py_binary(
    name = "cross_host_runner",
    testonly = True,
    srcs = ["cross_host_runner.py"],
    data = [
        "//frc/integration/cross_host:testdata/linux_rt.toml",
        "//frc/integration/cross_host:testdata/linux_rt_theia.toml",
        "//frc/integration/cross_host:testdata/mac_theia_vision.toml",
        "//frc/integration/cross_host:testdata/mac_vision.toml",
    ],
    legacy_create_init = False,
)
