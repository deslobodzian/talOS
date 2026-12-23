"""Hermetic WPILib 2027, MrcLib, and CTRE Phoenix 6 SystemCore SDK packages.

Fetches the pinned Linux aarch64 SystemCore prebuilt shared libraries and
matching C/C++ headers from WPILib's development Maven repository and CTRE's
release Maven repository into `@systemcore_sdk` (REQ-DEV-34). The repository
is fetched lazily only when `--config=systemcore` builds targets that depend on
`@systemcore_sdk//...`.
"""

_WPI_BASE = "https://frcmaven.wpi.edu/artifactory/development"
_CTRE_BASE = "https://maven.ctr-electronics.com/release"

_WPI_VERSION = "2027.0.0-alpha-8"
_MRCLIB_VERSION = "2027.1.0-alpha-1-116-g5288562"
_PHOENIX6_VERSION = "26.70.0-alpha-2"

# Each entry maps a Bazel target name inside `@systemcore_sdk` to its pinned
# Maven coordinates, exact SHA-256 digests, shared-library basename, and
# `DT_NEEDED` dependencies within `@systemcore_sdk`.
_COMPONENTS = {
    "mrclib": {
        "base": _WPI_BASE,
        "group": "org/wpilib/mrclib",
        "artifact": "mrclib-cpp",
        "version": _MRCLIB_VERSION,
        "headers_sha256": "1020629cbdd8218e9a13f72c1b31b284ee79ecbbc10373d44a938c873783e003",
        "lib_sha256": "505b960fed9f66661fc1f52baa10b85ebcf257bdb9f65dac08b9321169b65dc3",
        "so": "libMrcLib.so",
        # Maven's linuxsystemcore libMrcLib.so is a ~78 KB link-time stub; the
        # real 2.2 MB implementation talking to MrcCommDaemon lives in the
        # SystemCore OS at /usr/lib/libMrcLib.so and must NOT be bundled into
        # runfiles or talos_bundle/lib/.
        "system_provided": True,
        "deps": [],
    },
    "wpiutil": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpiutil",
        "artifact": "wpiutil-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "30b8a860cee7b46992d0239a345260d9e7271f837a76b071e89c7ccf790f0c0f",
        "lib_sha256": "bea33b2394ddc4fa8ae3aafbe4ad367e2b230da4db834ce4003a7564a1bfbf72",
        "so": "libwpiutil.so",
        "deps": [],
    },
    "wpinet": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpinet",
        "artifact": "wpinet-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "151f22f6c0f2b4a7b174cc4a3957695c8b90c6ab095e66fd92985a3174c55ed0",
        "lib_sha256": "8e8eccf3ca403505401eb101625d6f2cef4fc1492e47762014c5f9c45f8a0b57",
        "so": "libwpinet.so",
        "deps": [":wpiutil"],
    },
    "datalog": {
        "base": _WPI_BASE,
        "group": "org/wpilib/datalog",
        "artifact": "datalog-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "918b3dbc155ede64d98bec4dc5014023a48a70a720d778142dc16a3ee9352d69",
        "lib_sha256": "2d34dba68e253a8f0e47273bc156ae3ff1afa9f0ff67f7bc3e945c26f42d69f5",
        "so": "libdatalog.so",
        "deps": [":wpiutil"],
    },
    "ntcore": {
        "base": _WPI_BASE,
        "group": "org/wpilib/ntcore",
        "artifact": "ntcore-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "4bb6e3ab53410f10e769c38102029d08ecaaf01425ab181929458f2f7a0f2b43",
        "lib_sha256": "6ffc450f39c5d76d5c90ce96fade63988d0bacb1e04aba5e70bf3c1a0de51d07",
        "so": "libntcore.so",
        "deps": [":datalog", ":wpinet", ":wpiutil"],
    },
    "telemetry": {
        "base": _WPI_BASE,
        "group": "org/wpilib/telemetry",
        "artifact": "telemetry-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "a6c326e257c6cf08b25a5b98b106010d8ac8f7ae2fb18f5571fbbd2453b5fbde",
        "lib_sha256": "1ea32a824d1141929a301cd62ba340e95f03f781476823ae552b15dd125fdcd9",
        "so": "libtelemetry.so",
        "deps": [":wpiutil"],
    },
    "tunables": {
        "base": _WPI_BASE,
        "group": "org/wpilib/tunables",
        "artifact": "tunables-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "4538b44ca503ce366635cfb7ce1fa0dc644ba9c844ee9538149196c7522213d8",
        "lib_sha256": "f620ce6dc9ad059661810b832fb0466d340f44e5a7d5acf4221bfb5d55f427a2",
        "so": "libtunables.so",
        "deps": [":wpiutil"],
    },
    "wpimath": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpimath",
        "artifact": "wpimath-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "5de3ba845f5da514a0a92589b831d6f18d4de3ea60d25c285150ba4972340e02",
        "lib_sha256": "ebf8b3f5ad10b1a84f5ec7d17cd41580373ede5fe1d692d859ba3a06b358d1a5",
        "so": "libwpimath.so",
        "deps": [":telemetry", ":tunables", ":wpiutil"],
    },
    "fields": {
        "base": _WPI_BASE,
        "group": "org/wpilib/fields",
        "artifact": "fields-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "75caeeacd5d602b4fc78342b4ac7abd8e61de474f2e6533ac2fdf4c03d594113",
        "lib_sha256": "768a88c35fb25b378264c34aab684af29a488f053660fcb1c7b74ca1767373f8",
        "so": "libfields.so",
        "deps": [":wpimath", ":wpiutil"],
    },
    "hal": {
        "base": _WPI_BASE,
        "group": "org/wpilib/hal",
        "artifact": "hal-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "c274de2e1dded6b518fbe66f68c234bd8d889c3e5f283cf185d2f6797289066e",
        "lib_sha256": "8f257ed605c8cb128ff82fdc6085458ebffe63b3c6a3688b99045da1957b72a9",
        "so": "libwpiHal.so",
        "deps": [":datalog", ":mrclib", ":ntcore", ":wpinet", ":wpiutil"],
    },
    "wpilibc": {
        "base": _WPI_BASE,
        "group": "org/wpilib/wpilibc",
        "artifact": "wpilibc-cpp",
        "version": _WPI_VERSION,
        "headers_sha256": "fe71afe131304963a50fbcb595147f9f45511ae9a87b009ed7fafd8d008ce59c",
        "lib_sha256": "75d26553b4f2e9f6e1c2e719ef1afb4b1ac340cfda2c28a1edc0f7e34759e622",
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
        "headers_sha256": "3b043572a8488b0e7f96570894a7ec49f4472c7284c189a03937910bc9ddc44c",
        "lib_sha256": "eb925ce944d8cb6cab7fe75e0719dfa671c8ac89e3c4961da73c49d9caff9d34",
        "so": "libdrivers.so",
        "deps": [":wpilibc"],
    },
    "phoenix6_tools": {
        "base": _CTRE_BASE,
        "group": "com/ctre/phoenix6",
        "artifact": "tools",
        "version": _PHOENIX6_VERSION,
        "headers_sha256": "e746398fca3a71270c45ff0b3d147da2f187ff957fe8ff096c97d3dd0fe857c0",
        "lib_sha256": "94f47e069e88b6c478024c4fda179ea9b90ef490813bfcc3874be7bb9e96bd61",
        "so": "libCTRE_PhoenixTools.so",
        "deps": [":mrclib"],
    },
    "phoenix6_wpi": {
        "base": _CTRE_BASE,
        "group": "com/ctre/phoenix6",
        "artifact": "wpiapi-cpp",
        "version": _PHOENIX6_VERSION,
        "headers_sha256": "94207cb16417a81470877b761ccbc27aeae008b9299884c17a48f32c047b3d4a",
        "lib_sha256": "8b7f59e7661b0dca815ed5fd0daa9d21d8c648809e1c0b4164cdfda355d2595d",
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
