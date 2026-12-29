load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# Zero-RTMS, zero-talOS shared HTTP, file, path-confinement, and loopback
# server primitives for studio/bridge, studio/review, and studio/auto
# (REQ-SAFE-35).

# Hardened POSIX file descriptor RAII, bounded regular-file reading
# (O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC, EINTR retry, fstat S_ISREG),
# atomic regular-file writing (O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC +
# fsync + rename/link), and component-wise directory confinement.
cc_library(
    name = "files",
    srcs = [
        "atomic_write.cc",
        "bounded_file.cc",
        "path_confinement.cc",
    ],
    hdrs = [
        "atomic_write.h",
        "bounded_file.h",
        "path_confinement.h",
        "scoped_fd.h",
    ],
    visibility = ["//studio:__subpackages__"],
)

# Zero-dependency line-level TOML text utilities shared by studio/auto and
# studio/bridge (REQ-SAFE-35, REQ-SAFE-49).
cc_library(
    name = "toml_text_util",
    srcs = ["toml_text_util.cc"],
    hdrs = ["toml_text_util.h"],
    visibility = ["//studio:__subpackages__"],
)

# Comment-preserving line-level TOML section/key editor and optimistic SHA-256
# conflict verification shared by studio/bridge and studio/auto
# (REQ-SAFE-35, REQ-SAFE-49). Zero RTMS, IPC, or talOS dependencies.
cc_library(
    name = "toml_editor",
    srcs = ["toml_editor.cc"],
    hdrs = ["toml_editor.h"],
    visibility = ["//studio:__subpackages__"],
    deps = [
        ":files",
        ":toml_text_util",
    ],
)

# Static HTTP file serving shared by //studio/http:loopback, //studio/bridge,
# //studio/review, and //studio/auto: MIME lookup, hashed-asset Cache-Control,
# path containment, symlink-escape detection, and bounded file reading.
cc_library(
    name = "static_files",
    srcs = ["static_files.cc"],
    hdrs = ["static_files.h"],
    visibility = ["//studio:__subpackages__"],
    deps = [
        ":files",
    ],
)

# Socket-free HTTP response, static-file adapter, loopback Host/Origin checks,
# and strict fail-closed query parsing shared by studio/review and studio/auto.
cc_library(
    name = "loopback",
    srcs = ["loopback.cc"],
    hdrs = ["loopback.h"],
    visibility = ["//studio:__subpackages__"],
    deps = [
        ":static_files",
    ],
)

# Shared uWebSockets loopback server primitives: RFC 9110 status lines,
# exclusive 127.0.0.1 bind, duplicate-Host rejection, parameterized CORS/CSRF
# security headers, and clean shutdown.
cc_library(
    name = "uws_loopback",
    srcs = ["uws_loopback.cc"],
    hdrs = ["uws_loopback.h"],
    linkopts = select({
        "@platforms//os:windows": ["-DEFAULTLIB:ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = ["//studio:__subpackages__"],
    deps = [
        ":loopback",
        "@studio_usockets//:usockets",
        "@studio_uws//:uws",
    ],
)

# Shared loopback HTTP test harness: runfiles lookup, RAII spawned server
# process, and bounded-timeout raw/parsed TCP loopback HTTP client.
cc_library(
    name = "loopback_test_util",
    testonly = True,
    srcs = ["loopback_test_util.cc"],
    hdrs = ["loopback_test_util.h"],
    linkopts = select({
        "@platforms//os:windows": ["-DEFAULTLIB:ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = ["//studio:__subpackages__"],
    deps = [
        ":files",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "http_test",
    size = "small",
    srcs = ["http_test.cc"],
    deps = [
        ":files",
        ":loopback",
        ":static_files",
        ":toml_editor",
        ":toml_text_util",
        ":uws_loopback",
        "@googletest//:gtest_main",
        "@studio_uws//:uws",
    ],
)
