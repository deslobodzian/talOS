"""FlatBuffers message rules, schema linting, and topic grammar for talOS."""

load("@flatbuffers//:build_defs.bzl", "flatbuffer_library_public")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_library")
load("@rules_python//python:py_info.bzl", "PyInfo")

_TalosMessagesInfo = provider(
    doc = "The schema include tree of a talos_messages target.",
    fields = {
        "tree": "directory holding <include_prefix>/<file>.fbs for the target and all its deps",
    },
)

def _talos_schemas_impl(ctx):
    # One include root for the whole closure: each tree copies its deps'
    # trees, so `include "<prefix>/<file>.fbs";` resolves with a single -I and
    # a macro never has to name a transitive dep's output path.
    tree = ctx.actions.declare_directory(ctx.label.name)
    dep_trees = [dep[_TalosMessagesInfo].tree for dep in ctx.attr.deps]
    ctx.actions.run_shell(
        inputs = ctx.files.srcs + dep_trees,
        outputs = [tree],
        # chmod: copied trees are read-only, and a diamond copies a file twice.
        command = (
            'out="$1"; prefix="$2"; n="$3"; shift 3; ' +
            'for dep in "${@:1:$n}"; do ' +
            'cp -R "$dep/." "$out" && chmod -R u+w "$out" || exit 1; done; ' +
            'shift "$n"; mkdir -p "$out/$prefix" && ' +
            '{ [ "$#" -eq 0 ] || cp "$@" "$out/$prefix"; }'
        ),
        arguments = [tree.path, ctx.attr.include_prefix, str(len(dep_trees))] +
                    [t.path for t in dep_trees] + [f.path for f in ctx.files.srcs],
        mnemonic = "TalosSchemas",
        progress_message = "Laying out schemas of %{label}",
    )
    return [DefaultInfo(files = depset([tree])), _TalosMessagesInfo(tree = tree)]

_talos_schemas = rule(
    implementation = _talos_schemas_impl,
    attrs = {
        "srcs": attr.label_list(allow_files = [".fbs"], mandatory = True),
        "include_prefix": attr.string(mandatory = True),
        "deps": attr.label_list(providers = [_TalosMessagesInfo]),
    },
)

_TalosBfbsInfo = provider(
    doc = "The binary schemas (.bfbs) of a talos_messages target.",
    fields = {
        "schemas": "list of struct(bfbs = File, file = declaration file " +
                   "'//<include_prefix>/<name>.fbs', stem = '<name>')",
    },
)

_FLATC = Label("//third_party:flatc")
_FLATC_INCLUDE_PATHS = ["./", "$(GENDIR)", "$(BINDIR)"]
_DESCRIPTOR_GEN = Label("//talOS/build:descriptor_gen")

def _talos_bfbs_impl(ctx):
    # One reflection.Schema per schema, compiled from the include tree so
    # flatc records each type's declaration file as //<prefix>/<name>.fbs and
    # the generators can tell this package's structs from included ones. The
    # field-name lint runs in the same action: no .bfbs, so no C++ header
    # or Python module, while a numeric field lacks a unit suffix. flatc
    # records paths relative to the realpath of --bfbs-filenames, and the
    # sandbox symlinks each input file elsewhere, so it compiles a real copy.
    tree = ctx.attr.schemas[_TalosMessagesInfo].tree
    schemas = []
    for src in ctx.files.srcs:
        stem = src.basename.removesuffix(".fbs")
        out = ctx.actions.declare_file("%s/%s.bfbs" % (ctx.label.name, stem))
        file = "//%s/%s" % (ctx.attr.include_prefix, src.basename)
        ctx.actions.run_shell(
            inputs = [tree],
            tools = [ctx.executable._flatc, ctx.executable._gen],
            outputs = [out],
            command = (
                'tmp="$(mktemp -d)" && trap \'rm -rf "$tmp"\' EXIT && ' +
                'cp -RL "$2/." "$tmp" && ' +
                '"$1" --binary --schema --bfbs-filenames "$tmp" -I "$tmp" ' +
                '-o "$(dirname "$4")" "$tmp/$3" && "$5" lint "$4" "//$3"'
            ),
            arguments = [
                ctx.executable._flatc.path,
                tree.path,
                file.removeprefix("//"),
                out.path,
                ctx.executable._gen.path,
            ],
            mnemonic = "TalosBfbs",
            progress_message = "Compiling and linting schema %s of %%{label}" % src.basename,
        )
        schemas.append(struct(bfbs = out, file = file, stem = stem))
    return [
        DefaultInfo(files = depset([s.bfbs for s in schemas])),
        _TalosBfbsInfo(schemas = schemas),
    ]

_talos_bfbs = rule(
    implementation = _talos_bfbs_impl,
    attrs = {
        "srcs": attr.label_list(allow_files = [".fbs"], mandatory = True),
        "schemas": attr.label(mandatory = True, providers = [_TalosMessagesInfo]),
        "include_prefix": attr.string(mandatory = True),
        "_flatc": attr.label(
            default = _FLATC,
            executable = True,
            cfg = "exec",
        ),
        "_gen": attr.label(default = _DESCRIPTOR_GEN, executable = True, cfg = "exec"),
    },
)

def _talos_cc_descriptors_impl(ctx):
    # <stem>_descriptor.h beside flatc's <stem>_generated.h, so both include
    # as "<prefix>/<stem>_...h" through the talos_messages cc_library; flatc
    # writes `#include "<prefix>/<stem>_descriptor.h"` into every generated
    # header (--cpp-include), so a struct's user always sees Descriptor<M>.
    headers = []
    for schema in ctx.attr.bfbs[_TalosBfbsInfo].schemas:
        out = ctx.actions.declare_file(schema.stem + "_descriptor.h")
        ctx.actions.run(
            executable = ctx.executable._gen,
            inputs = [schema.bfbs],
            outputs = [out],
            arguments = [
                "cc",
                schema.bfbs.path,
                schema.file,
                out.path,
                ctx.attr.messages_label,
            ],
            mnemonic = "TalosDescriptorCc",
            progress_message = "Generating C++ descriptors of %s" % schema.file,
        )
        headers.append(out)
    return [DefaultInfo(files = depset(headers))]

_talos_cc_descriptors = rule(
    implementation = _talos_cc_descriptors_impl,
    attrs = {
        "bfbs": attr.label(mandatory = True, providers = [_TalosBfbsInfo]),
        "messages_label": attr.string(mandatory = True),
        "_gen": attr.label(default = _DESCRIPTOR_GEN, executable = True, cfg = "exec"),
    },
)

def _flatc_py_tree_impl(ctx):
    # One directory output, so the generated modules (one per struct, plus a
    # package __init__.py per namespace) need not be listed: what flatc emits
    # is decided by the schema, which a macro cannot read. descriptor_gen
    # then appends each struct's TALOS_SCHEMA_* attributes to its module.
    out = ctx.actions.declare_directory(ctx.label.name)
    schemas = ctx.attr.schemas[_TalosMessagesInfo].tree
    bfbs = ctx.attr.bfbs[_TalosBfbsInfo].schemas
    inputs = ctx.files.srcs + [schemas] + [s.bfbs for s in bfbs]

    # A topics-only package (no srcs) has no flatc output: its namespace
    # package is just __init__.py and topics.py.
    command = (
        'flatc="$1" out="$2" tree="$3" gen="$4" ns="$5" topics="$6" n="$7"; ' +
        'shift 7; if [ "$n" -gt 0 ]; then "$flatc" -p --python-typing ' +
        '-I "$tree" -o "$out" "${@:1:$n}" || exit 1; else ' +
        'mkdir -p "$out/$ns" && : > "$out/$ns/__init__.py"; fi; shift "$n"; ' +
        'while [ "$#" -gt 0 ]; do "$gen" py "$1" "$2" "$out" || exit 1; ' +
        "shift 2; done"
    )
    topics = ""
    if ctx.file.topics:
        # topics.py joins the namespace's package, so it imports beside the
        # structs: `from <namespace> import topics`.
        inputs.append(ctx.file.topics)
        topics = ctx.file.topics.path
        command += (
            '; if [ ! -f "$out/$ns/__init__.py" ]; then ' +
            'echo "talos_messages: topics need the schema namespace to be ' +
            'the include prefix, $ns" >&2; exit 1; fi && ' +
            'cp "$topics" "$out/$ns/topics.py"'
        )
    arguments = [
        ctx.executable._flatc.path,
        out.path,
        schemas.path,
        ctx.executable._gen.path,
        ctx.attr.namespace,
        topics,
        str(len(ctx.files.srcs)),
    ] + [f.path for f in ctx.files.srcs]
    for s in bfbs:
        arguments += [s.bfbs.path, s.file]
    ctx.actions.run_shell(
        inputs = inputs,
        tools = [ctx.executable._flatc, ctx.executable._gen],
        outputs = [out],
        command = command,
        arguments = arguments,
        mnemonic = "FlatcPython",
        progress_message = "Generating Python flatbuffers for %{label}",
    )
    import_path = ctx.workspace_name + "/" + out.short_path
    if out.short_path.startswith("../"):
        import_path = out.short_path[3:]
    return [
        DefaultInfo(files = depset([out]), runfiles = ctx.runfiles(files = [out])),
        PyInfo(
            transitive_sources = depset([out]),
            imports = depset([import_path]),
        ),
    ]

_flatc_py_tree = rule(
    implementation = _flatc_py_tree_impl,
    attrs = {
        "srcs": attr.label_list(allow_files = [".fbs"], mandatory = True),
        "schemas": attr.label(mandatory = True, providers = [_TalosMessagesInfo]),
        "bfbs": attr.label(mandatory = True, providers = [_TalosBfbsInfo]),
        "topics": attr.label(allow_single_file = [".py"]),
        "namespace": attr.string(),
        "_flatc": attr.label(
            default = _FLATC,
            executable = True,
            cfg = "exec",
        ),
        "_gen": attr.label(default = _DESCRIPTOR_GEN, executable = True, cfg = "exec"),
    },
)

# The topic grammar of talOS/NAMING.md, mirroring naming::CheckTopicName in
# talOS/introspection/names.h (the authority). //talOS/build:topic_grammar_test
# checks that the two agree on a set of names and that these tables hold
# exactly names.h's roles, abbreviations and direction suffixes.
_MAX_TOPIC_BYTES = 31
_MAX_SEGMENT_BYTES = 24
TALOS_TOPIC_ROLES = ["state", "status", "event", "telemetry", "target", "request", "command"]
TALOS_TOPIC_ABBREVIATIONS = {
    "acc": "acceleration",
    "cfg": "config",
    "cmd": "command",
    "cnt": "count",
    "drive": "drivetrain",
    "ds": "driver_station",
    "dt": "drivetrain",
    "idx": "index",
    "msg": "message",
    "odom": "odometry",
    "pkt": "packet",
    "pos": "position",
    "req": "request",
    "st": "state",
    "stat": "status",
    "tgt": "target",
    "tlm": "telemetry",
    "vel": "velocity",
}
TALOS_TOPIC_DIRECTION_SUFFIXES = ["_in", "_out", "_pub", "_sub", "_tx", "_rx", "_topic", "_send", "_recv"]
_LOWERCASE = "abcdefghijklmnopqrstuvwxyz"
_SEGMENT_CHARACTERS = _LOWERCASE + "0123456789_"
_SEGMENT_KINDS = ["owner", "role", "qualifier", "qualifier"]

def _segment_problem(segment, what):
    quoted = "%s '%s'" % (what, segment)
    if not segment:
        return what + " is empty"
    if len(segment) > _MAX_SEGMENT_BYTES:
        return "%s is %d characters; the limit is %d" % (quoted, len(segment), _MAX_SEGMENT_BYTES)
    if segment[0] not in _LOWERCASE.elems():
        return quoted + " must start with a lowercase letter"
    for c in segment.elems():
        if c not in _SEGMENT_CHARACTERS.elems():
            return quoted + " contains '%s'; segments are lowercase letters, digits and underscores" % c
    if "__" in segment:
        return quoted + " has a doubled underscore"
    if segment.endswith("_"):
        return quoted + " ends with an underscore"
    if segment in TALOS_TOPIC_ABBREVIATIONS:
        return quoted + " is an abbreviation; use '%s'" % TALOS_TOPIC_ABBREVIATIONS[segment]
    for suffix in TALOS_TOPIC_DIRECTION_SUFFIXES:
        if len(segment) > len(suffix) and segment.endswith(suffix):
            return quoted + " encodes direction in '%s'; direction belongs to the endpoint, not the name" % suffix
    return None

def talos_topic_problem(topic):
    """Why `topic` breaks the naming grammar (talOS/NAMING.md), or None.

    Args:
      topic: a topic name such as "/drivetrain/target/teleop".

    Returns:
      A message naming the broken rule, or None for a valid name.
    """
    quoted = "topic '%s'" % topic
    if not topic:
        return "topic name is empty"
    if not topic.startswith("/"):
        return quoted + " must start with '/'"
    if len(topic) > _MAX_TOPIC_BYTES:
        return "%s is %d characters; the limit is %d" % (quoted, len(topic), _MAX_TOPIC_BYTES)
    if topic.endswith("/"):
        return quoted + " ends with '/'"
    if "//" in topic:
        return quoted + " has an empty segment"
    segments = topic[1:].split("/")
    if len(segments) < 2 or len(segments) > 4:
        return quoted + " has %d segments; the form is /owner/role[/qualifier[/qualifier]]" % len(segments)
    for i, segment in enumerate(segments):
        problem = _segment_problem(segment, _SEGMENT_KINDS[i])
        if problem:
            return quoted + ": " + problem
    if segments[1] not in TALOS_TOPIC_ROLES:
        return quoted + ": role '%s' is not one of %s" % (segments[1], ", ".join(TALOS_TOPIC_ROLES))
    return None

def _is_lower_snake_case(key):
    if not key or key[0] not in _LOWERCASE.elems() or key.endswith("_") or "__" in key:
        return False
    for c in key.elems():
        if c not in _SEGMENT_CHARACTERS.elems():
            return False
    return True

def _check_topics(topics):
    seen_cc = {}
    for key, topic in topics.items():
        if not _is_lower_snake_case(key):
            fail("talos_messages: topic key %r must be a lower_snake_case name" % key)
        cc_name = "k" + "".join([part.capitalize() for part in key.split("_")])
        if cc_name in seen_cc:
            fail("talos_messages: topic keys %r and %r collide as C++ constant %s" % (seen_cc[cc_name], key, cc_name))
        seen_cc[cc_name] = key
        problem = talos_topic_problem(topic)
        if problem:
            fail("talos_messages: %s (talOS/NAMING.md)" % problem)

def _heredoc_genrule(name, out, content):
    native.genrule(
        name = name,
        outs = [out],
        cmd = "cat << 'EOF' > $@\n" + content + "EOF\n",
        visibility = ["//visibility:private"],
    )

def _dep_target(dep, suffix):
    # Maps a talos_messages label to a sibling target in the same package:
    # "//a/b:messages" + "_py" -> "//a/b:messages_py", ":messages" likewise.
    # A bare "//a/b" means target "b".
    if ":" in dep:
        return dep + suffix
    return dep + ":" + dep.split("/")[-1] + suffix

def talos_messages(
        name,
        srcs,
        topics = {},
        include_prefix = None,
        deps = [],
        visibility = ["//visibility:public"]):
    """A package's FlatBuffers messages and topic names, for C++ and Python.

    Provides:
      :<name>     cc_library. #include "<prefix>/<fbs_basename>_generated.h";
                  with `topics`, also "<prefix>/topics.h".
                  <prefix> defaults to the package's basename.
                  "<prefix>/<fbs_basename>_descriptor.h" specializes
                  talos::Descriptor<M> for each struct the file declares
                  (talOS/schema/descriptor.h).
      :<name>_py  py_library whose modules import as <namespace>.<Struct>;
                  with `topics`, also <namespace>.topics. Each struct class
                  carries TALOS_SCHEMA_NAME, TALOS_SCHEMA_HASH and
                  TALOS_SCHEMA_BFBS, the values Descriptor<M> holds.
      :<name>_bfbs  one <fbs_basename>.bfbs (reflection.Schema) per schema.

    Every numeric struct field must end in a unit suffix from
    talOS/schema/unit_suffix.h; bools, enums and
    structs need none. A field without one fails the build.

    Messages are .fbs structs with `namespace <package>;` -- never talos.*,
    which would collide with the `talos` framework package in Python.

    Topic names are spelled once, in `topics`, and read the same way in both
    languages. topics = {"teleop_target": "/intake/target/teleop"} gives
      C++:    #include "intake/topics.h"   intake::topics::kTeleopTarget
      Python: from intake import topics     topics.TELEOP_TARGET
    The topics namespace is the include prefix, which must then be the
    schema's namespace. One topics dict per package.

    A schema can use another package's types: list that package's
    talos_messages target in `deps` and write
    `include "<dep_prefix>/<file>.fbs";` in the .fbs, where <dep_prefix> is
    the dependency's include prefix. C++ then includes
    "<dep_prefix>/<file>_generated.h" (resolved through the dep's cc_library)
    and Python imports the dep's namespace (resolved through its _py library).
    Deps are transitive.

    At a repository root the package path is empty, so pass `include_prefix`
    explicitly there (the scaffolder always does).

    Args:
      name: the cc_library; the py_library is name + "_py".
      srcs: .fbs schemas. Empty for a topics-only package whose messages
        all come from `deps` (a pose estimator publishing
        geometry.PoseEstimate): `:<name>` is then topics.h plus the deps and
        `:<name>_py` is `<prefix>.topics`.
      topics: lower_snake_case name -> topic.
      include_prefix: overrides the include prefix.
      deps: other talos_messages targets this package's schemas include.
      visibility: of both libraries.
    """
    if include_prefix == None:
        include_prefix = native.package_name().split("/")[-1]
    if not include_prefix:
        fail("talos_messages: cannot default include_prefix at a repository " +
             "root (empty package path); pass include_prefix explicitly, " +
             "usually the subsystem name")
    _check_topics(topics)
    label = str(native.package_relative_label(name))
    hdrs = []
    topics_py = None
    if topics:
        cc_lines = [
            "// Topic names of %s, generated by talos_messages." % label,
            "#pragma once",
            "",
            "namespace %s::topics {" % include_prefix,
        ]
        py_lines = [
            '"""Topic names of %s, generated by talos_messages."""' % label,
            "",
        ]
        for key, topic in topics.items():
            cc_name = "k" + "".join([part.capitalize() for part in key.split("_")])
            cc_lines.append('inline constexpr const char* %s = "%s";' % (cc_name, topic))
            py_lines.append('%s = "%s"' % (key.upper(), topic))
        cc_lines.append("}  // namespace %s::topics" % include_prefix)
        _heredoc_genrule(name + "_topics_h", "topics.h", "\n".join(cc_lines) + "\n")
        hdrs = [":topics.h"]
        topics_py = name + "_topics.py"
        _heredoc_genrule(name + "_topics_py", topics_py, "\n".join(py_lines) + "\n")
    schemas_name = name + "_schemas"
    _talos_schemas(
        name = schemas_name,
        srcs = srcs,
        include_prefix = include_prefix,
        deps = [_dep_target(dep, "_schemas") for dep in deps],
        visibility = visibility,
    )
    bfbs_name = name + "_bfbs"
    _talos_bfbs(
        name = bfbs_name,
        srcs = srcs,
        schemas = ":" + schemas_name,
        include_prefix = include_prefix,
        visibility = visibility,
    )
    _talos_messages_py(name, srcs, schemas_name, bfbs_name, topics_py, include_prefix, deps, visibility)
    if not srcs:
        # Topics only: every message the package uses comes from `deps` (a
        # pose estimator publishing geometry.PoseEstimate), so flatc has
        # nothing to compile and the library is topics.h plus the deps.
        if not topics:
            fail("talos_messages: %s has neither srcs nor topics" % label)
        cc_library(
            name = name,
            hdrs = hdrs,
            strip_include_prefix = ".",
            include_prefix = include_prefix,
            deps = list(deps),
            visibility = visibility,
        )
        return
    fbs_name = name + "_fbs"

    # --no-includes suppresses #include of dep schemas; drop it once this
    # package has deps, and keep each include's prefix so the generated
    # #include names the dep's include prefix (resolved through its cc_library).
    # Every generated header includes the package's descriptor headers, which
    # only forward-declare the structs they describe.
    descriptor_includes = [
        "--cpp-include %s/%s_descriptor.h" % (
            include_prefix,
            src.split("/")[-1].split(":")[-1].removesuffix(".fbs"),
        )
        for src in srcs
    ]
    flatc_args = [
        "--gen-object-api",
        "--gen-compare",
        "--gen-mutable",
        "--reflect-names",
        "--cpp-ptr-type flatbuffers::unique_ptr",
        "--scoped-enums",
        "--keep-prefix",
    ] + descriptor_includes
    if not deps:
        flatc_args = [
            "--gen-object-api",
            "--gen-compare",
            "--no-includes",
            "--gen-mutable",
            "--reflect-names",
            "--cpp-ptr-type flatbuffers::unique_ptr",
            "--scoped-enums",
        ] + descriptor_includes
    fbs_srcs = fbs_name + "_srcs"
    output_headers = [
        "%s_generated.h" % s.replace(".fbs", "").split("/")[-1].split(":")[-1]
        for s in srcs
    ]
    flatbuffer_library_public(
        name = fbs_srcs,
        srcs = srcs,
        outs = output_headers,
        language_flag = "-c",
        includes = [":" + schemas_name] if deps else [],
        include_paths = _FLATC_INCLUDE_PATHS + (["$(location :%s)" % schemas_name] if deps else []),
        flatc_path = _FLATC,
        # flatbuffers' DEFAULT_FLATC_ARGS plus --scoped-enums: a schema enum
        # `enum IntakeCommand : ubyte { Idle, Intake }` is a C++ enum class,
        # spelled IntakeCommand::Intake.
        flatc_args = flatc_args,
        visibility = ["//visibility:private"],
    )
    _talos_cc_descriptors(
        name = name + "_descriptors",
        bfbs = ":" + bfbs_name,
        messages_label = label,
        visibility = ["//visibility:private"],
    )
    # Depend on @flatbuffers//:runtime_cc (header-only) rather than
    # flatbuffer_cc_library's default @flatbuffers//:flatbuffers, which drags
    # the full flatc IDL parser into every target build.
    cc_library(
        name = name,
        hdrs = hdrs + [":" + fbs_srcs, ":" + name + "_descriptors"],
        features = ["-parse_headers"],
        strip_include_prefix = ".",
        include_prefix = include_prefix,
        deps = [
            Label("@flatbuffers//:runtime_cc"),
            str(Label("//talOS/schema:descriptor")),
        ] + list(deps),
        visibility = visibility,
    )

def _talos_messages_py(name, srcs, schemas_name, bfbs_name, topics_py, include_prefix, deps, visibility):
    _flatc_py_tree(
        name = name + "_py_gen",
        srcs = srcs,
        schemas = ":" + schemas_name,
        bfbs = ":" + bfbs_name,
        topics = topics_py,
        namespace = include_prefix,
        visibility = ["//visibility:private"],
    )
    py_library(
        name = name + "_py",
        deps = [":" + name + "_py_gen", Label("//third_party:flatbuffers_py")] + [_dep_target(dep, "_py") for dep in deps],
        visibility = visibility,
    )
