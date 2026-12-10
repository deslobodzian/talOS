load("@aspect_bazel_lib//lib:copy_to_bin.bzl", "copy_to_bin")
load("@rules_python//python:defs.bzl", "py_test")

# Offline top-down FRC season field PNGs (2022-2026) and pixel-scale catalog
# for Studio Auto visualization (MIT-licensed assets; see LICENSE).
copy_to_bin(
    name = "images",
    srcs = [
        "2022.png",
        "2023.png",
        "2024.png",
        "2025.png",
        "2026.png",
        "catalog.json",
    ],
    visibility = ["//visibility:public"],
)

py_test(
    name = "catalog_test",
    size = "small",
    srcs = ["catalog_test.py"],
    data = [":images"],
    legacy_create_init = False,
)
