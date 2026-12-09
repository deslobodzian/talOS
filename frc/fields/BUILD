load("@aspect_bazel_lib//lib:copy_to_bin.bzl", "copy_to_bin")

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
    visibility = ["//studio:__subpackages__"],
)
