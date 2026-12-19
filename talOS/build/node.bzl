"""Node build rules and macros for C++ and Python talOS nodes."""

load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_shared_library.bzl", "cc_shared_library")
load("@rules_python//python:defs.bzl", "py_binary")

TalosNodeInfo = provider(
    doc = "Talos node metadata and runtime information",
    fields = {
        "node_name": "logical name of the node (string)",
        "node_target": "full Bazel target label (string)",
        "executable": "File representing the main executable",
        "runfiles": "Runfiles object containing the runtime closure",
        "language": "'cpp' or 'python'",
    },
)

def _talos_node_impl(ctx):
    binary_info = ctx.attr.binary[DefaultInfo]
    out_exec = ctx.actions.declare_file(ctx.label.name)
    ctx.actions.symlink(
        output = out_exec,
        target_file = ctx.executable.binary,
        is_executable = True,
    )
    runfiles = ctx.runfiles(transitive_files = binary_info.default_runfiles.files).merge(binary_info.default_runfiles)
    node_info = TalosNodeInfo(
        node_name = ctx.attr.node_name,
        node_target = ctx.attr.node_target,
        executable = out_exec,
        runfiles = runfiles,
        language = ctx.attr.language,
    )
    return [
        DefaultInfo(
            executable = out_exec,
            runfiles = runfiles,
        ),
        node_info,
    ]

talos_node = rule(
    implementation = _talos_node_impl,
    executable = True,
    attrs = {
        "binary": attr.label(
            mandatory = True,
            executable = True,
            cfg = "target",
        ),
        "node_name": attr.string(mandatory = True),
        "node_target": attr.string(mandatory = True),
        "language": attr.string(mandatory = True, values = ["cpp", "python"]),
    },
)

def talos_cc_node(
        name,
        node_name,
        srcs,
        deps = [],
        node_target = None,
        visibility = None,
        testonly = None,
        **kwargs):
    """A C++ talOS node: sources ending in TALOS_NODE(Class).

    TALOS_NODE_NAME and TALOS_NODE_TARGET reach the sources as string-literal
    local_defines, so the node's identity is spelled once, here. The binary
    depends on //talOS/node and is wrapped in talos_node (TalosNodeInfo) for
    bundles.

    Args:
      name: target name; the talos_node rule. The binary is name + "_bin".
      node_name: the node's subsystem name (its [subsystems.<name>] key).
      srcs: C++ sources, one of which uses TALOS_NODE.
      deps: libraries the sources use (messages, talOS/devices, ...).
      node_target: defaults to this label.
      visibility: of the talos_node target (public by default).
      testonly: of every rule generated: True for a test fixture, which only
        a testonly bundle or a test can carry. check_node_matrix skips a
        package whose node rules all set it.
      **kwargs: passed to the cc_binary.
    """

    # A bundle copies the binary to bin/<name> and its shared libraries
    # to lib/ (talos_bundle), so the binary also searches
    # ../lib beside Bazel's own runfiles rpaths.
    linkopts = kwargs.pop("linkopts", []) + select({
        Label("@platforms//os:macos"): ["-Wl,-rpath,@loader_path/../lib"],
        "//conditions:default": ["-Wl,-rpath,$$ORIGIN/../lib"],
    })
    if not node_target:
        node_target = str(native.package_relative_label(name))
        if node_target.startswith("@@//"):
            node_target = node_target[2:]
    caller_local_defines = kwargs.pop("local_defines", None)
    local_defines = [
        'TALOS_NODE_NAME=\\"%s\\"' % node_name,
        'TALOS_NODE_TARGET=\\"%s\\"' % node_target,
    ]
    if caller_local_defines != None:
        local_defines = caller_local_defines + local_defines
    node_dep = Label("//talOS/node")
    bin_name = name + "_bin"
    cc_binary(
        name = bin_name,
        srcs = srcs,
        deps = deps + [node_dep],
        linkopts = linkopts,
        local_defines = local_defines,
        testonly = testonly,
        visibility = ["//visibility:private"],
        **kwargs
    )
    talos_node(
        name = name,
        binary = ":" + bin_name,
        node_name = node_name,
        node_target = node_target,
        language = "cpp",
        testonly = testonly,
        visibility = visibility if visibility != None else ["//visibility:public"],
    )

def talos_cc_shared_node(
        name,
        srcs,
        deps = [],
        visibility = None,
        testonly = None,
        tags = None,
        **kwargs):
    """A shared library of C++ nodes for talos.cpp_node.

    The sources export node classes with TALOS_EXPORT_NODE(name, Class). The
    library links the talOS framework dynamically, from
    //talOS/node_api:libtalos_node.so: Python loads that library first, so the
    hosted classes run on the process's one copy of Node, the devices layer
    and their statics and extension types. A library that linked its own
    copy would run that copy against libtalos_node's Node. Anything else in
    `deps` is linked into the library.

    On Linux the library carries its file name as its soname and links with
    -z defs, so a symbol neither it nor libtalos_node.so defines fails the
    link instead of the load (macOS's linker refuses one already).

    Args:
      name: the library's file name, e.g. "libmechanisms.so"; talos.cpp_node
        takes "<package>/<name>".
      srcs: C++ sources using TALOS_EXPORT_NODE.
      deps: libraries the sources use (the node classes, messages, ...).
      visibility: of the shared library.
      testonly: of both rules.
      tags: of both rules.
      **kwargs: passed to the cc_library that compiles `srcs` (copts,
        defines, hdrs, ...).
    """
    objects = name.removesuffix(".so") + "_exports"
    cc_library(
        name = objects,
        srcs = srcs,
        deps = deps + [Label("//talOS/node")],
        # The talos_cpp_node_<name> entry points are referenced by nothing
        # but dlsym.
        alwayslink = True,
        testonly = testonly,
        tags = tags,
        visibility = ["//visibility:private"],
        **kwargs
    )
    cc_shared_library(
        name = name,
        shared_lib_name = name,
        dynamic_deps = [Label("//talOS/node_api:libtalos_node.so")],
        features = ["set_soname"],
        user_link_flags = select({
            Label("@platforms//os:linux"): ["-Wl,-z,defs"],
            "//conditions:default": [],
        }),
        testonly = testonly,
        tags = tags,
        visibility = visibility,
        deps = [":" + objects],
    )

def talos_py_node(
        name,
        node_name,
        main,
        class_name,
        deps = [],
        data = [],
        node_target = None,
        visibility = None,
        testonly = None,
        **kwargs):
    """A Python talOS node: class `class_name` of the file `main`.

    Generates the runner that calls talos.run(Class), as a py_binary wrapped
    in talos_node (TalosNodeInfo) for bundles. The file is loaded by path
    (talos.load), so it may share its name with its message package.

    Args:
      name: target name; the talos_node rule. The binary is name + "_bin".
      node_name: the node's subsystem name (its [subsystems.<name>] key).
      main: the node's .py file, relative to this package.
      class_name: the node class in `main`.
      deps: libraries `main` imports (messages_py, ...).
      data: runtime files.
      node_target: defaults to this label.
      visibility: of the talos_node target (public by default).
      testonly: of every rule generated, as in talos_cc_node.
      **kwargs: passed to the py_binary.
    """
    if not node_target:
        node_target = str(native.package_relative_label(name))
        if node_target.startswith("@@//"):
            node_target = node_target[2:]
    runner_py = name + "_runner.py"
    content = (
        "import os, sys, py_sanitizer_wrapper\n" +
        "py_sanitizer_wrapper.reexec_if_needed()\n" +
        "import talos\n" +
        "node = talos.load(os.path.join(os.path.dirname(__file__), \"%s\"))\n" % main +
        "sys.exit(talos.run(node.%s, \"%s\", \"%s\"))\n" % (class_name, node_name, node_target)
    )
    native.genrule(
        name = name + "_runner_gen",
        outs = [runner_py],
        cmd = "cat << 'EOF' > $@\n" + content + "EOF\n",
        testonly = testonly,
        visibility = ["//visibility:private"],
    )

    bin_name = name + "_bin"
    py_binary(
        name = bin_name,
        srcs = [runner_py, main],
        main = runner_py,
        legacy_create_init = False,
        deps = deps + [
            Label("//talOS/build:py_sanitizer_wrapper"),
            Label("//talOS/python:talos"),
        ],
        data = data,
        testonly = testonly,
        visibility = ["//visibility:private"],
        **kwargs
    )

    talos_node(
        name = name,
        binary = ":" + bin_name,
        node_name = node_name,
        node_target = node_target,
        language = "python",
        testonly = testonly,
        visibility = visibility if visibility != None else ["//visibility:public"],
    )
