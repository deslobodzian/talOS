"""Hermetic WPILib 2027, MrcLib, and CTRE Phoenix 6 SystemCore SDK packages.

Fetches the pinned Linux aarch64 SystemCore prebuilt shared libraries and
matching C/C++ headers from WPILib's release Maven repository and CTRE's
release Maven repository into `@systemcore_sdk` (REQ-DEV-34). The repository
is fetched lazily only when `--config=systemcore` builds targets that depend on
`@systemcore_sdk//...`.
"""

_WPI_BASE = "https://frcmaven.wpi.edu/artifactory/release"
_CTRE_BASE = "https://maven.ctr-electronics.com/release"

_WPI_VERSION = "2027.1-1.0-beta"
_MRCLIB_VERSION = "2027.1.3"
_PHOENIX6_VERSION = "27.0.0-beta-1"

# Each entry maps a Bazel target name inside `@systemcore_sdk` to its pinned
# Maven coordinates, exact SHA-256 digests, shared-library basename, and
# `DT_NEEDED` dependencies within `@systemcore_sdk`.
_COMPONENTS = {
    "mrclib": {
        "base": _WPI_BASE,
        "group": "org/wpilib/mrclib",
        "artifact": "mrclib-cpp",
        "version": _MRCLIB_VERSION,
        "headers_sha256": "5a259c5bc18f98127f0367bb3de3c75815df63e611d9e1d90248c1ddd0d4cfd0",
        "lib_sha256": "53bb1c6c7526bdfd12b4713468fd08dcead0cff2a0a1e2640a590092895efa84",
        "so": "libMrcLib.so",
        # Maven's linuxsystemcore libMrcLib.so is a ~80 KB link-time stub; the
        # real implementation talking to MrcCommDaemon lives in the SystemCore
        # OS at /usr/lib/libMrcLib.so and must NOT be bundled into runfiles or
        # talos_bundle/lib/.
        "system_provided": True,
        "deps": [],
    },
    "wpiutil": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpiutil",
        "artifact": "wpiutil-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "313a9ba2cb39b33fd35c5cbd11fa31c803247460a0174a651aa7ce1193b7b967",
        "lib_sha256": "2a21d5c57e75a06e5f6b3755c45eeb91f4dee313e1e242b4cbff5d26c6450477",
        "so": "libwpiutil.so",
        "deps": [],
    },
    "wpinet": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpinet",
        "artifact": "wpinet-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "7fa526447950364959772a5c88f39024e5a51c6c5cf51fdc44199e944ec7e4bb",
        "lib_sha256": "a0462fbe238e5b76dab0bb43cc1cf5d17636ec75fb33c068b9b063b72e7551ad",
        "so": "libwpinet.so",
        "deps": [":wpiutil"],
    },
    "datalog": {
        "base": _WPI_BASE,
        "group": "org/wpilib/datalog",
        "artifact": "datalog-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "4324b31673f09079b69706e7e3c90daa63f31c87a046f512a119adc965dbe4e0",
        "lib_sha256": "9084384a274fa3a78c492e0c624afecc92f4152ba9700c549ff9ac1f1e12d079",
        "so": "libdatalog.so",
        "deps": [":wpiutil"],
    },
    "ntcore": {
        "base": _WPI_BASE,
        "group": "org/wpilib/ntcore",
        "artifact": "ntcore-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "b2195b46b24f992e46664b6accb7c0905cdfcecd0d6a3f17c88eb6fb3cd56ab1",
        "lib_sha256": "abdbcc37eab14b6bc6c4f46dd1ae7e376dc7998102a91e4d65b0df0d0b58ac7c",
        "so": "libntcore.so",
        "deps": [":datalog", ":wpinet", ":wpiutil"],
    },
    "telemetry": {
        "base": _WPI_BASE,
        "group": "org/wpilib/telemetry",
        "artifact": "telemetry-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "935036fc814e22df6239334233a55d6df95ae1424a752c17236358b0813f0fa4",
        "lib_sha256": "d9a336f6f8ddc016a1e9faaf2be5a871776c08dac4aa9b4b0e1c6fe2cd7eb195",
        "so": "libtelemetry.so",
        "deps": [":wpiutil"],
    },
    "tunables": {
        "base": _WPI_BASE,
        "group": "org/wpilib/tunables",
        "artifact": "tunables-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "cd53952c577156ef0c97973aaa83c15c0df083e30e3190e3d648c142512dd54d",
        "lib_sha256": "d6a624a578dc8cfb28342e95aca19995c61bc597e1175e5a94b93c7b0097f908",
        "so": "libtunables.so",
        "deps": [":wpiutil"],
    },
    "wpimath": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpimath",
        "artifact": "wpimath-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "c6f62fc21174249df2af866352ba312f419eefb0669a1e4bcf7e18c7cc2ee85f",
        "lib_sha256": "12715d0f3d6ada43cf87fe461dab6ed3c2f3d21f37fb6e7b36d59c8f26e37edc",
        "so": "libwpimath.so",
        "deps": [":telemetry", ":tunables", ":wpiutil"],
    },
    "fields": {
        "base": _WPI_BASE,
        "group": "org/wpilib/fields",
        "artifact": "fields-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "216176526ab1ee69561fa81b48b6b3b69879cc29e7a138b12936852bdb01c824",
        "lib_sha256": "f315594e60abc11c1335e0a8f917df73ab3fa40674fb7cd0ef276ff4fbd604b1",
        "so": "libfields.so",
        "deps": [":wpimath", ":wpiutil"],
    },
    "hal": {
        "base": _WPI_BASE,
        "group": "org/wpilib/hal",
        "artifact": "hal-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "685045e349de94f9aedfe1981712b619396558dd95e4fce737d9739ec2209b33",
        "lib_sha256": "6191e773ddd7eee5f4eb30f9ceb5b20be904eba08af06229ffba037a4eb64dfb",
        "so": "libwpiHal.so",
        "deps": [":datalog", ":mrclib", ":ntcore", ":wpinet", ":wpiutil"],
    },
    "wpilibc": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpilibc",
        "artifact": "wpilibc-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "428b044732b6a13f8e28393a85c26d9e33e390a636d9871e6d414f694613466e",
        "lib_sha256": "145ae4213e692c1150b460419c0e43f834c7e0b0ccb2677dfc65eaeb0ecf98b4",
        "so": "libwpilibc.so",
        "deps": [
            ":datalog",
            ":hal",
            ":mrclib",
            ":ntcore",
            ":telemetry",
            ":tunables",
            ":wpimath",
            ":wpinet",
            ":wpiutil",
        ],
    },
    "drivers": {
        "base": _WPI_BASE,
        "group": "org/wpilib/drivers",
        "artifact": "drivers-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "79a08bb90ff209c073bd2c26b734b8cd3f630ca1f05011b4d9d415849d2017e9",
        "lib_sha256": "c5b69d17812942dfceb7508487ce74a210bb5677300a3a06a33f96c24f801009",
        "so": "libdrivers.so",
        "deps": [":wpilibc"],
    },
    "phoenix6_tools": {
        "base": _CTRE_BASE,
        "group": "com/ctre/phoenix6",
        "artifact": "tools",
        "version": _PHOENIX6_VERSION,
        "headers_sha256": "c597c0dac034b41b80f94461cfdf85627bf002fa6616ec82f7c016117d13a2a1",
        "lib_sha256": "b8c192a10c003d924094860581ae2af962abbd42a6ba737f760253106b878233",
        "so": "libCTRE_PhoenixTools.so",
        "deps": [":mrclib"],
    },
    "phoenix6_wpi": {
        "base": _CTRE_BASE,
        "group": "com/ctre/phoenix6",
        "artifact": "wpiapi-cpp",
        "version": _PHOENIX6_VERSION,
        "headers_sha256": "301eccbaf54b858677521e10b667db3b9bae54d43b81704fc90e431dd051b540",
        "lib_sha256": "deb7e9ad1aaffd0cc42c19d0a9f72e338786c5c38c0ed21185d0a7a22f7a5295",
        "so": "libCTRE_Phoenix6_WPI.so",
        "deps": [
            ":drivers",
            ":fields",
            ":hal",
            ":phoenix6_tools",
            ":wpilibc",
        ],
    },
}

def _maven_url(spec, classifier):
    return "{base}/{group}/{artifact}/{version}/{artifact}-{version}-{classifier}.zip".format(
        base = spec["base"],
        group = spec["group"],
        artifact = spec["artifact"],
        version = spec["version"],
        classifier = classifier,
    )

def _systemcore_sdk_repo_impl(rctx):
    build_lines = [
        'load("@rules_cc//cc:cc_import.bzl", "cc_import")',
        'load("@rules_cc//cc:cc_library.bzl", "cc_library")',
        "",
        'package(default_visibility = ["//visibility:public"])',
        "",
        '_SYSTEMCORE_COMPAT = ["@talos//talOS/build/toolchains/systemcore:systemcore"]',
        "",
    ]

    for key in sorted(_COMPONENTS.keys()):
        spec = _COMPONENTS[key]
        rctx.download_and_extract(
            url = _maven_url(spec, "headers"),
            output = "include/" + key,
            sha256 = spec["headers_sha256"],
        )

        # Upstream archives (notably wpimath) ship stray BUILD.bazel/MODULE.bazel
        # files that would create nested packages and break root globs.
        for stray in ("BUILD", "BUILD.bazel", "MODULE.bazel"):
            rctx.delete("include/{}/{}".format(key, stray))
        rctx.download_and_extract(
            url = _maven_url(spec, "linuxsystemcore"),
            output = "libs/" + key,
            sha256 = spec["lib_sha256"],
        )

        so_rel = "libs/{key}/linux/systemcore/shared/{so}".format(
            key = key,
            so = spec["so"],
        )
        deps_repr = ", ".join(['":_{}_so"'.format(key)] + ['"{}"'.format(d) for d in spec["deps"]])
        if spec.get("system_provided", False):
            import_lines = [
                "cc_import(",
                '    name = "_{key}_so",'.format(key = key),
                '    interface_library = "{so_rel}",'.format(so_rel = so_rel),
                "    system_provided = True,",
                "    target_compatible_with = _SYSTEMCORE_COMPAT,",
                '    visibility = ["//visibility:private"],',
                ")",
            ]
        else:
            import_lines = [
                "cc_import(",
                '    name = "_{key}_so",'.format(key = key),
                '    shared_library = "{so_rel}",'.format(so_rel = so_rel),
                "    target_compatible_with = _SYSTEMCORE_COMPAT,",
                '    visibility = ["//visibility:private"],',
                ")",
            ]
        build_lines.extend(import_lines + [
            "",
            "cc_library(",
            '    name = "{key}",'.format(key = key),
            '    hdrs = glob(["include/{key}/**/*.h", "include/{key}/**/*.hpp", "include/{key}/**/*.inc"], allow_empty = True),'.format(key = key),
            '    textual_hdrs = glob(["include/{key}/**/*.mac", "include/{key}/Eigen/*"], allow_empty = True),'.format(key = key),
            '    includes = ["include/{key}"],'.format(key = key),
            "    target_compatible_with = _SYSTEMCORE_COMPAT,",
            "    deps = [{deps}],".format(deps = deps_repr),
            ")",
            "",
        ])

    rctx.file("BUILD.bazel", "\n".join(build_lines))

_systemcore_sdk_repo = repository_rule(
    implementation = _systemcore_sdk_repo_impl,
    doc = "Downloads and exposes pinned WPILib 2027, MrcLib, and Phoenix 6 SystemCore libraries.",
)

def _systemcore_sdk_ext_impl(_mctx):
    _systemcore_sdk_repo(name = "systemcore_sdk")

systemcore_sdk_ext = module_extension(
    implementation = _systemcore_sdk_ext_impl,
)
