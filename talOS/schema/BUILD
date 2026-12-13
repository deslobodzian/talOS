load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("//talOS/build:contract.bzl", "talos_messages")

package(default_visibility = ["//visibility:public"])

# talos::Descriptor<M>, specialized by talos_messages for each struct.
cc_library(
    name = "descriptor",
    hdrs = ["descriptor.h"],
)

# talos::schema::Identity: a topic's schema name, hash and .bfbs, plus the
# framework layouts' identities (talos.Bytes, talos.hardware.Packet,
# talos.TargetEnvelope<M>).
cc_library(
    name = "identity",
    hdrs = ["identity.h"],
    deps = [":descriptor"],
)

# talos::schema::VerifySchema: structural verification plus raw BaseType range
# validation over every reflection::Type in a .bfbs schema; ValueSize, the
# bounds-checked size of a struct field's value. Header-only so
# targets inside libtalos_node.so can share it without affecting link closures.
cc_library(
    name = "verify",
    hdrs = ["verify.h"],
    deps = ["@flatbuffers//:runtime_cc"],
)

# talos::schema::DecodeToText and DecodeToJson: a payload as text or structured
# JSON from its Identity's .bfbs (flatbuffers/reflection.h), for log_dump.
cc_library(
    name = "decode",
    srcs = ["decode.cc"],
    hdrs = ["decode.h"],
    implementation_deps = [":field_path"],
    deps = [
        ":identity",
        ":verify",
        "@flatbuffers//:runtime_cc",
        "@nlohmann_json//:json",
    ],
)

cc_test(
    name = "decode_test",
    size = "small",
    srcs = ["decode_test.cc"],
    deps = [
        ":decode",
        ":test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
        "@nlohmann_json//:json",
    ],
)

# talos::schema::ResolveField and friends: a struct's scalar fields by
# slash-separated path from its .bfbs, encoded from configuration values
# (teleop) and read per tick (telemetry).
cc_library(
    name = "field_path",
    srcs = ["field_path.cc"],
    hdrs = ["field_path.h"],
    deps = [
        ":verify",
        "@flatbuffers//:runtime_cc",
    ],
)

cc_test(
    name = "field_path_test",
    size = "small",
    srcs = ["field_path_test.cc"],
    deps = [
        ":field_path",
        ":identity",
        ":test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "verify_fuzz_test",
    size = "small",
    srcs = ["verify_fuzz_test.cc"],
    deps = [
        ":decode",
        ":field_path",
        ":identity",
        ":schema_hash",
        ":test_messages",
        ":verify",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

# The METHODOLOGY §6 unit suffixes the field-name lint checks against.
cc_library(
    name = "unit_suffix",
    hdrs = ["unit_suffix.h"],
)

cc_test(
    name = "unit_suffix_test",
    size = "small",
    srcs = ["unit_suffix_test.cc"],
    deps = [
        ":unit_suffix",
        "@googletest//:gtest_main",
    ],
)

# talos::schema::struct_hash over upstream flatbuffers/reflection.h types.
cc_library(
    name = "schema_hash",
    srcs = ["schema_hash.cc"],
    hdrs = ["schema_hash.h"],
    implementation_deps = [":identity"],
    deps = [
        ":verify",
        "@flatbuffers//:runtime_cc",
    ],
)

# Python classes for upstream reflection.fbs (`import reflection`): the
# flatbuffers wheel does not ship them. One module (and .pyi stub) per
# reflection.fbs type, as flatc --python names them.
_REFLECTION_TYPES = [
    "AdvancedFeatures",
    "BaseType",
    "Enum",
    "EnumVal",
    "Field",
    "KeyValue",
    "Object",
    "RPCCall",
    "Schema",
    "SchemaFile",
    "Service",
    "Type",
]

genrule(
    name = "reflection_py_gen",
    srcs = ["@flatbuffers//reflection:reflection_fbs_schema"],
    outs = ["reflection/__init__.py"] + [
        "reflection/%s.%s" % (t, ext)
        for t in _REFLECTION_TYPES
        for ext in ("py", "pyi")
    ],
    cmd = "$(execpath @flatbuffers//:flatc) -p --python-typing -o $(RULEDIR) $(SRCS)",
    tools = ["@flatbuffers//:flatc"],
    visibility = ["//visibility:private"],
)

py_library(
    name = "reflection_py",
    srcs = [":reflection_py_gen"],
    imports = ["."],
    deps = ["@pypi//flatbuffers"],
)

# `import talos_schema`: struct lookup and struct_hash from .bfbs bytes,
# equal to C++'s.
py_library(
    name = "talos_schema",
    srcs = ["talos_schema/__init__.py"],
    imports = ["."],
    deps = [":reflection_py"],
)

# Descriptor fixtures: nested structs, fixed arrays, enums of two widths and
# mixed alignment. include_prefix keeps them out of the `schema` namespace.
talos_messages(
    name = "test_messages",
    srcs = ["testdata/shapes.fbs"],
    include_prefix = "schema_test",
    visibility = [
        "//talOS/devices:__pkg__",
        "//talOS/introspection:__pkg__",
        "//talOS/launcher:__pkg__",
        "//talOS/python:__pkg__",
        "//talOS/telemetry:__pkg__",
        "//talOS/teleop:__pkg__",
    ],
)

# schema_variant in separately compiled spellings so struct names stay the
# same: a comment/whitespace change, same-size type/name/offset/alignment/enum
# changes, trailing padding, nested struct rename, and fixed-array length.
_VARIANTS = [
    "aligned_reading",
    "array_len_2",
    "array_len_3",
    "float_level",
    "float_level_reformatted",
    "int_level",
    "padded_reading",
    "renamed_enum",
    "renamed_enum_value",
    "renamed_level",
    "renamed_struct",
    "renumbered_kind",
    "signed_kind",
    "swapped_fields",
]

genrule(
    name = "variants",
    srcs = ["testdata/variants/%s.fbs" % v for v in _VARIANTS],
    outs = ["variants/%s.bfbs" % v for v in _VARIANTS],
    cmd = "tmp=$$(mktemp -d) && trap 'rm -rf $$tmp' EXIT && " +
          "mkdir $$tmp/variants && cp $(SRCS) $$tmp/variants && " +
          "$(execpath @flatbuffers//:flatc) --binary --schema " +
          "--bfbs-filenames $$tmp -o $(RULEDIR)/variants $$tmp/variants/*.fbs",
    tools = ["@flatbuffers//:flatc"],
    # rtms_test attaches the float/int variants to prove the attach check.
    visibility = ["//talOS/rtms:__pkg__"],
)

# TALOS_VARIANT_<NAME>: the runfile of variants/<name>.bfbs.
_VARIANT_ENV = {
    "TALOS_VARIANT_" + v.upper(): "$(rlocationpath variants/%s.bfbs)" % v
    for v in _VARIANTS
}

cc_test(
    name = "schema_hash_test",
    size = "small",
    srcs = ["schema_hash_test.cc"],
    data = ["variants/%s.bfbs" % v for v in _VARIANTS],
    env = _VARIANT_ENV,
    deps = [
        ":descriptor",
        ":schema_hash",
        ":test_messages",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Python's struct_hash against the C++-generated TALOS_SCHEMA_HASH.
py_test(
    name = "schema_hash_py_test",
    size = "small",
    srcs = ["schema_hash_py_test.py"],
    data = ["variants/%s.bfbs" % v for v in _VARIANTS] + [
        "//talOS/build:descriptor_gen",
    ],
    env = dict(
        _VARIANT_ENV,
        TALOS_DESCRIPTOR_GEN = "$(rlocationpath //talOS/build:descriptor_gen)",
    ),
    legacy_create_init = False,
    main = "schema_hash_py_test.py",
    deps = [
        ":reflection_py",
        ":talos_schema",
        ":test_messages_py",
        "//talOS/build/messages_deps_test/consumer:messages_py",
        "//talOS/build/messages_deps_test/geometry:messages_py",
        "@pypi//flatbuffers",
        "@rules_python//python/runfiles",
    ],
)

# Python's struct_hash against C++'s (descriptor_gen) on seeded generated
# schemas compiled by flatc.
py_test(
    name = "schema_hash_differential_test",
    size = "small",
    srcs = ["schema_hash_differential_test.py"],
    data = [
        "//talOS/build:descriptor_gen",
        "@flatbuffers//:flatc",
    ],
    env = {
        "TALOS_DESCRIPTOR_GEN": "$(rlocationpath //talOS/build:descriptor_gen)",
        "TALOS_FLATC": "$(rlocationpath @flatbuffers//:flatc)",
    },
    legacy_create_init = False,
    main = "schema_hash_differential_test.py",
    deps = [
        ":talos_schema",
        "@rules_python//python/runfiles",
    ],
)
