"""Deployable bundle and config-source guard rules for talOS."""

load("@aspect_bazel_lib//lib:stamping.bzl", "STAMP_ATTRS", "maybe_stamp")
load("//tools:sync_manifest.bzl", "manifest_freshness_stamp")
load(":node.bzl", "TalosNodeInfo")

# The bridge the launcher starts unless the config's [robot] hardware_node
# names another.
DEFAULT_HARDWARE_NODE = Label("//talOS/bridge:hardware_node")

def _bundle_label(label):
    """`label` as a bundle manifest spells it.

    That is //pkg:name in the main repository, @@repo//pkg:name in any other.
    """
    raw = str(label)
    if raw.startswith("@@//"):
        return raw[2:]
    if raw.startswith("@//"):
        return raw[1:]
    return raw

# Config files must be source files of the repository: tools/check_commissioning.py
# guards AGENTS.md by reading the committed `.toml` files, so a config a rule
# generates (a genrule's robot.toml, written from a file of another name or by
# a script) could deploy `commissioned = true` or physical CAN ids it never
# judged. A bundle refuses any generated config or config file. A sim or
# graph test, whose runfiles also hold programs and Studio's pages, refuses
# at analysis a generated config and any generated `.toml` its `data`, its
# nodes, its hardware node or the launcher provides or carries in its
# runfiles (config load reads no other name as a config; a committed `.toml`
# among them is the check's to judge), and in a build step a `.toml` inside
# a generated directory among them.

def _generated_files(files, what, every_file):
    """One line per File of `files` a rule generated (only `.toml`s unless `every_file`)."""
    return [
        "%s %s, made by %s" % (what, f.short_path, _bundle_label(f.owner))
        for f in files
        if not f.is_source and (every_file or f.extension == "toml")
    ]

def _runfiles_of(target):
    info = target[DefaultInfo]
    return [r for r in [info.default_runfiles, info.data_runfiles] if r]

def _generated_entries(runfiles_list):
    """The (path, File) pairs of `runfiles_list` that are a generated `.toml` or directory.

    A `.toml` is one by its runfiles path or its file's extension, so a
    symlink of either name counts.
    """
    found = []
    for f in depset(transitive = [r.files for r in runfiles_list]).to_list():
        if not f.is_source and (f.is_directory or f.extension == "toml"):
            found.append((f.short_path, f))
    entries = depset(transitive = [r.symlinks for r in runfiles_list] +
                                  [r.root_symlinks for r in runfiles_list])
    for entry in entries.to_list():
        f = entry.target_file
        if not f.is_source and (f.is_directory or f.extension == "toml" or entry.path.endswith(".toml")):
            found.append((entry.path, f))
    return found

def _generated_in_runfiles(targets):
    """What `targets` carry in their runfiles that a rule generated.

    Returns (problems, directories): a line per generated `.toml`, naming
    each target that carries it, and a dict from each generated directory to
    the labels of the targets that carry it. One pass over all their
    runfiles finds nothing in a sim's or graph test's usual case; only then
    is each target's own runfiles read, to name it.
    """
    if not _generated_entries([r for t in targets for r in _runfiles_of(t)]):
        return [], {}
    problems = {}
    directories = {}
    for target in targets:
        label = _bundle_label(target.label)
        for path, f in _generated_entries(_runfiles_of(target)):
            if f.is_directory:
                directories.setdefault(f, {})[label] = True
            else:
                problems["%s, in the runfiles of %s" % (path, label)] = True
    return problems.keys(), directories

def _refuse_generated_configs(macro, label, problems):
    """Fails analysis of `macro` target `label` when `problems` names a generated config file."""
    if problems:
        fail(("%s %s: %s is not a source file of the repository. " +
              "tools/check_commissioning.py judges only committed .toml files, so a " +
              "generated config could carry commissioned = true or physical CAN ids " +
              "no check saw (AGENTS.md, REQ-DEV-33): commit the file and name it.") %
             (macro, _bundle_label(label), "; ".join(problems)))

def _talos_config_sources_impl(ctx):
    owner = ctx.label.same_package_label(ctx.attr.owner)
    carried, directories = _generated_in_runfiles([ctx.attr.config] + ctx.attr.data + ctx.attr.programs)
    _refuse_generated_configs(
        ctx.attr.macro,
        owner,
        _generated_files([ctx.file.config], "config", every_file = True) +
        _generated_files(ctx.files.data + ctx.files.programs, "config file", every_file = False) +
        carried,
    )
    for target in ctx.attr.data + ctx.attr.programs:
        for f in target[DefaultInfo].files.to_list():
            if f.is_directory and not f.is_source:
                directories.setdefault(f, {})[_bundle_label(target.label)] = True

    # Analysis cannot see a generated directory's files (Studio's built
    # pages are one), and a config can name a file in one: a build step
    # looks into each and fails on a .toml there, naming the targets that
    # brought it. The sim or test carries its stamp, so building them runs it.
    if not directories:
        return [DefaultInfo()]
    stamp = ctx.actions.declare_file(ctx.label.name + ".directories_hold_no_config")
    check = ctx.file._directory_check
    pairs = []
    for directory, labels in directories.items():
        pairs += [directory.path, ", ".join(labels.keys())]
    ctx.actions.run_shell(
        inputs = directories.keys(),
        tools = [check],
        outputs = [stamp],
        command = 'check="$1"; shift; exec /bin/sh "$check" "$@"',
        arguments = [check.path, stamp.path, "%s %s" % (ctx.attr.macro, _bundle_label(owner))] + pairs,
        mnemonic = "TalosConfigDirectoryCheck",
        progress_message = "Looking for configs in the generated directories of %{label}",
    )
    return [DefaultInfo(files = depset([stamp]), runfiles = ctx.runfiles(files = [stamp]))]

# What talos_graph_test and talos_sim add to their data, so that their
# analysis fails on a generated config (_refuse_generated_configs), and
# their build on a .toml in a generated directory of their runfiles.
_talos_config_sources = rule(
    implementation = _talos_config_sources_impl,
    attrs = {
        "config": attr.label(mandatory = True, allow_single_file = True),
        "data": attr.label_list(allow_files = True),
        "macro": attr.string(mandatory = True),
        "owner": attr.string(mandatory = True, doc = "The macro target's name"),
        "programs": attr.label_list(
            allow_files = True,
            doc = "The launcher, the hardware node and the nodes the runner carries",
        ),
        "_directory_check": attr.label(
            default = Label("//talOS/build:config_directory_check.sh"),
            allow_single_file = True,
        ),
    },
)

def talos_config_sources(name, macro, config, data, programs, kwargs, testonly):
    """Declares `name`'s _talos_config_sources check rule.

    Args:
      name: owning macro target name; the check target is `name + "_config_sources"`.
      macro: macro kind reported on failure (e.g. `"talos_graph_test"`).
      config: robot TOML label.
      data: extra data labels carried by the runner.
      programs: launcher, hardware node, and node labels carried by the runner.
      kwargs: caller kwargs forwarding tags, target_compatible_with, visibility.
      testonly: whether the generated check target is testonly.

    Returns:
      Package-relative label of the declared `_talos_config_sources` target.
    """
    check = name + "_config_sources"
    _talos_config_sources(
        name = check,
        config = config,
        data = data,
        macro = macro,
        owner = name,
        programs = programs,
        tags = kwargs.get("tags", []),
        target_compatible_with = kwargs.get("target_compatible_with"),
        testonly = testonly,
        visibility = kwargs.get("visibility"),
    )
    return native.package_relative_label(":" + check)

def _resolve_config(ctx, manifest_stamp):
    """Runs the configuration resolver on ctx's config; returns its JSON.

    The JSON names every subsystem's node and holds the effective config, so
    the bundle builder can compare `nodes` with what the config launches. The
    manifest check's stamp is an input: a stale manifest reports itself, with
    the regenerate command, before the resolver meets a file it was not given.
    """
    resolved = ctx.actions.declare_file(ctx.label.name + "_resolved.json")

    # As in the manifest check, the resolver reads the config's files by
    # their paths from the root of the config's repository.
    workspace_root = ctx.attr.config.label.workspace_root
    config_path = ctx.file.config.path
    if workspace_root:
        config_path = config_path.removeprefix(workspace_root + "/")
    ctx.actions.run_shell(
        inputs = depset([ctx.file.config, manifest_stamp] + ctx.files.config_files),
        tools = [ctx.attr._resolve[DefaultInfo].files_to_run],
        outputs = [resolved],
        command = 'root="$PWD"; cd "$root/$4" && "$root/$1" "$2" > "$root/$3"',
        arguments = [ctx.executable._resolve.path, config_path, resolved.path, workspace_root],
        mnemonic = "TalosResolveConfig",
        progress_message = "Resolving the config of %{label}",
    )
    return resolved

def _talos_bundle_impl(ctx):
    # The bundle ships these files and nothing else of the config's.
    _refuse_generated_configs(
        "talos_bundle",
        ctx.label,
        _generated_files([ctx.file.config], "config", every_file = True) +
        _generated_files(ctx.files.config_files, "config file", every_file = True),
    )
    bundle_dir = ctx.actions.declare_directory(ctx.label.name)
    run_script = ctx.actions.declare_file(ctx.label.name + ".sh")

    launcher_exec = ctx.executable.launcher
    launcher_runfiles = ctx.attr.launcher[DefaultInfo].default_runfiles.files

    manifest_stamp = manifest_freshness_stamp(
        ctx,
        ctx.file.config,
        ctx.file.manifest,
        ctx.files.config_files,
        ctx.attr._manifest_sync[DefaultInfo].files_to_run,
    )
    resolved = _resolve_config(ctx, manifest_stamp)
    direct_inputs = [launcher_exec, ctx.file.config, manifest_stamp, resolved]
    direct_inputs.extend(ctx.files.config_files)
    transitive_inputs = [launcher_runfiles]

    nodes_spec = []
    for node in ctx.attr.nodes:
        if TalosNodeInfo in node:
            info = node[TalosNodeInfo]
            n_name = info.node_name
            n_target = info.node_target
            n_exec = info.executable
            n_rf = info.runfiles
            n_lang = info.language
        else:
            default_info = node[DefaultInfo]
            n_exec = default_info.files_to_run.executable
            n_rf = default_info.default_runfiles
            n_target = _bundle_label(node.label)
            if node.label.name == "node":
                if node.label.package:
                    n_name = node.label.package.split("/")[-1]
                elif node.label.repo_name:
                    n_name = node.label.repo_name.split("+")[0].split("~")[0] or node.label.name
                else:
                    n_name = node.label.name
            else:
                n_name = node.label.name
            n_lang = "cpp"

        direct_inputs.append(n_exec)
        rf_list = []
        lib_list = []
        n_repo_mapping = None
        if n_lang == "python":
            ftr = node[DefaultInfo].files_to_run
            rm = ftr.repo_mapping_manifest if ftr else None
            if rm:
                direct_inputs.append(rm)
                n_repo_mapping = rm.path
        if n_rf and n_rf.files:
            transitive_inputs.append(n_rf.files)
            if n_lang == "python":
                for f in n_rf.files.to_list():
                    if f.short_path.startswith("../"):
                        rf_rel = f.short_path[3:]
                    else:
                        rf_rel = "_main/" + f.short_path
                    rf_list.append({
                        "src_path": f.path,
                        "rf_rel": rf_rel,
                    })
            else:
                # A C++ node is copied without its runfiles, so the shared
                # libraries it links go to lib/, which talos_cc_node's rpath
                # names.
                for f in n_rf.files.to_list():
                    if f.extension in ("dylib", "so") or ".so." in f.basename:
                        lib_list.append({"src_path": f.path, "name": f.basename})
        node_spec = {
            "name": n_name,
            "target": n_target,
            "label": _bundle_label(node.label),
            "language": n_lang,
            "src_path": n_exec.path,
            "runfiles": rf_list,
            "shared_libs": lib_list,
        }
        if n_repo_mapping:
            node_spec["repo_mapping"] = n_repo_mapping
        nodes_spec.append(node_spec)

    # Each config file keeps its path relative to the config, so `include`,
    # `path` and `defaults` resolve in the bundle as they do in the source tree.
    config_files_spec = [
        {"src_path": f.path, "short_path": f.short_path}
        for f in ctx.files.config_files
    ]

    # Studio: the bridge binary and the built webroot, both or neither. The
    # robot's BUILD names them; talOS names no studio/ label.
    studio_spec = None
    if bool(ctx.attr.studio_bridge) != bool(ctx.attr.studio_webroot):
        fail("talos_bundle: set studio_bridge and studio_webroot together, or neither")
    if ctx.attr.studio_bridge:
        bridge_exec = ctx.executable.studio_bridge
        webroot = ctx.file.studio_webroot
        direct_inputs.extend([bridge_exec, webroot])
        studio_spec = {
            "bridge_path": bridge_exec.path,
            "bridge_label": _bundle_label(ctx.attr.studio_bridge.label),
            "webroot_path": webroot.path,
        }

    # Optional non-config static assets (e.g. companion web UIs like Theia's
    # built web/dist). bundle_builder refuses any `.toml` file inside them so
    # tools/check_commissioning.py remains the sole gate on configs (REQ-DEV-33).
    assets_spec = []
    for target, dest in sorted(ctx.attr.assets.items(), key = lambda item: item[1]):
        files = target[DefaultInfo].files.to_list()
        if len(files) != 1:
            fail("talos_bundle %s: asset %s must provide exactly one file or directory (got %d)" % (
                _bundle_label(ctx.label),
                _bundle_label(target.label),
                len(files),
            ))
        asset_file = files[0]
        direct_inputs.append(asset_file)
        assets_spec.append({
            "src_path": asset_file.path,
            "dest": dest,
            "label": _bundle_label(target.label),
        })

    spec = {
        "bundle_version": 1,
        "launcher_path": launcher_exec.path,
        "config": {"src_path": ctx.file.config.path, "short_path": ctx.file.config.short_path},
        "config_files": config_files_spec,
        "nodes": nodes_spec,
        "default_hardware_node": _bundle_label(DEFAULT_HARDWARE_NODE),
        "studio": studio_spec,
        "assets": assets_spec,
        # deploy.sh install refuses a bundle built testonly (it may carry
        # testonly nodes, test fixtures) outside a Bazel test.
        "testonly": ctx.attr.testonly,
    }

    spec_file = ctx.actions.declare_file(ctx.label.name + "_spec.json")
    ctx.actions.write(
        output = spec_file,
        content = json.encode(spec),
    )

    direct_inputs.append(spec_file)
    arguments = [
        "--spec",
        spec_file.path,
        "--resolved",
        resolved.path,
        "--out",
        bundle_dir.path,
    ]

    # Pass Bazel's `_repo_mapping` manifests (from the launcher, nodes, and
    # Studio bridge) so bundle_builder maps canonical repo names to the main
    # repository's real apparent names instead of guessing from `+` suffixes.
    repo_mapping_targets = [ctx.attr.launcher] + list(ctx.attr.nodes)
    if ctx.attr.studio_bridge:
        repo_mapping_targets.append(ctx.attr.studio_bridge)
    seen_repo_mappings = {}
    for target in repo_mapping_targets:
        ftr = target[DefaultInfo].files_to_run
        rm = ftr.repo_mapping_manifest if ftr else None
        if rm and rm not in seen_repo_mappings:
            seen_repo_mappings[rm] = True
            direct_inputs.append(rm)
            arguments += ["--repo-mapping", rm.path]

    # Also pass apparent -> canonical repo pairs extracted in the caller's
    # repository context by the talos_bundle macro: when every target in the
    # bundle lives in an external repo (e.g. @my_talos), none of their
    # repo_mapping_manifests carry `source == ""` rows.
    for apparent, canonical in sorted(ctx.attr.apparent_repos.items()):
        arguments += ["--apparent-repo", "%s=%s" % (apparent, canonical)]

    # The source revision only under --stamp (--config=release): the status
    # file changes with every commit, so an unstamped bundle never reads it
    # and stays cached.
    stamp = maybe_stamp(ctx)
    if stamp:
        direct_inputs.append(stamp.stable_status_file)
        arguments += ["--stable-status", stamp.stable_status_file.path]

    ctx.actions.run(
        executable = ctx.attr._builder[DefaultInfo].files_to_run,
        outputs = [bundle_dir],
        inputs = depset(direct = direct_inputs, transitive = transitive_inputs),
        arguments = arguments,
        mnemonic = "TalosBundle",
        progress_message = "Assembling Talos bundle %s" % ctx.label.name,
    )

    bundle_rel = bundle_dir.short_path
    bundle_name = ctx.label.name

    run_script_content = """#!/usr/bin/env bash
set -e

BUNDLE_REL="{bundle_rel}"
BUNDLE_DIR=""

if [[ -n "${{RUNFILES_DIR:-}}" ]]; then
  for d in "${{RUNFILES_DIR}}/_main/${{BUNDLE_REL}}" "${{RUNFILES_DIR}}/${{BUNDLE_REL}}" "${{RUNFILES_DIR}}"/*/"${{BUNDLE_REL}}"; do
    if [[ -d "$d" ]]; then
      BUNDLE_DIR="$d"
      break
    fi
  done
fi

if [[ -z "${{BUNDLE_DIR}}" && -d "${{0}}.runfiles" ]]; then
  for d in "${{0}}.runfiles/_main/${{BUNDLE_REL}}" "${{0}}.runfiles/${{BUNDLE_REL}}" "${{0}}.runfiles"/*/"${{BUNDLE_REL}}"; do
    if [[ -d "$d" ]]; then
      BUNDLE_DIR="$d"
      break
    fi
  done
fi

if [[ -z "${{BUNDLE_DIR}}" ]]; then
  SCRIPT_DIR="$(cd "$(dirname "${{BASH_SOURCE[0]}}")" && pwd)"
  if [[ -d "${{SCRIPT_DIR}}/{bundle_name}" ]]; then
    BUNDLE_DIR="${{SCRIPT_DIR}}/{bundle_name}"
  elif [[ -d "${{SCRIPT_DIR}}/${{BUNDLE_REL}}" ]]; then
    BUNDLE_DIR="${{SCRIPT_DIR}}/${{BUNDLE_REL}}"
  fi
fi

if [[ -z "${{BUNDLE_DIR}}" || ! -d "${{BUNDLE_DIR}}" ]]; then
  echo "Error: cannot find bundle directory for {bundle_name} at ${{BUNDLE_REL}}" >&2
  exit 1
fi

exec "${{BUNDLE_DIR}}/run.sh" "$@"
""".format(
        bundle_rel = bundle_rel,
        bundle_name = bundle_name,
    )

    ctx.actions.write(
        output = run_script,
        content = run_script_content,
        is_executable = True,
    )

    return [
        DefaultInfo(
            executable = run_script,
            files = depset([bundle_dir, run_script]),
            runfiles = ctx.runfiles(files = [bundle_dir, run_script]).merge(ctx.attr.launcher[DefaultInfo].default_runfiles),
        ),
    ]

_talos_bundle = rule(
    implementation = _talos_bundle_impl,
    executable = True,
    attrs = dict({
        "nodes": attr.label_list(
            mandatory = True,
            doc = "Every node the config launches, each providing TalosNodeInfo or DefaultInfo: " +
                  "the hardware node ([robot] hardware_node, default //talOS/bridge:hardware_node) " +
                  "and the NODES of its generated manifest. The build fails on any other set.",
        ),
        "config": attr.label(
            mandatory = True,
            allow_single_file = True,
            doc = "The robot.toml config file",
        ),
        "manifest": attr.label(
            mandatory = True,
            allow_single_file = [".bzl"],
            doc = "The generated <stem>_manifest.bzl beside config",
        ),
        "config_files": attr.label_list(
            allow_files = True,
            default = [],
            doc = "Every file the config reads besides itself: the CONFIG_FILES of its generated manifest",
        ),
        "launcher": attr.label(
            default = Label("//talOS/launcher:launcher"),
            executable = True,
            cfg = "target",
            doc = "The launcher binary",
        ),
        "studio_bridge": attr.label(
            executable = True,
            cfg = "target",
            doc = "The Studio bridge binary (the robot's [studio] bridge) that " +
                  "--start-studio-bridge starts from the bundle. Set with studio_webroot.",
        ),
        "studio_webroot": attr.label(
            allow_single_file = True,
            doc = "The built Studio site, one directory holding index.html, that " +
                  "the bundled bridge serves. Set with studio_bridge.",
        ),
        "assets": attr.label_keyed_string_dict(
            allow_files = True,
            default = {},
            doc = "Optional static asset files or directories ({target: bundle_rel_dest}) " +
                  "copied into the bundle (e.g. companion web UIs). Refuses any .toml file " +
                  "and any reserved bundle root (config, bin, lib, python, studio).",
        ),
        "apparent_repos": attr.string_dict(
            default = {},
            doc = "Apparent-to-canonical repo names extracted in the caller's repository context.",
        ),
        "_builder": attr.label(
            default = Label("//talOS/build:bundle_builder"),
            executable = True,
            cfg = "exec",
        ),
        "_resolve": attr.label(
            default = Label("//talOS/configuration:resolve"),
            executable = True,
            cfg = "exec",
        ),
        "_manifest_sync": attr.label(
            default = Label("//tools:sync_manifest"),
            executable = True,
            cfg = "exec",
        ),
    }, **STAMP_ATTRS),
)

def _extract_apparent_repos(targets):
    """Maps apparent repo names seen in caller target strings to canonical names."""
    mapping = {}
    for item in targets:
        if not item or type(item) != "string":
            continue
        if not item.startswith("@") or item.startswith("@@"):
            continue
        if "//" in item:
            apparent = item[1:].split("//", 1)[0]
        elif ":" not in item:
            apparent = item[1:]
        else:
            continue
        if not apparent or apparent in mapping:
            continue
        canonical = native.package_relative_label(item).repo_name
        mapping[apparent] = canonical if canonical else "_main"
    return mapping

def talos_bundle(name, config, **kwargs):
    """Assembles a deployable bundle of exactly the nodes `config` launches.

    The build fails when the config's generated manifest is stale, or when
    `nodes` is not the hardware node ([robot] hardware_node, default
    //talOS/bridge:hardware_node) plus the manifest's NODES. Analysis fails,
    naming the file and the rule that makes it, when `config` or a file of
    `config_files` is not a source file of the repository (a genrule's
    output, directly or through an alias or filegroup):
    tools/check_commissioning.py judges only committed configs (AGENTS.md).

    bundle_manifest.toml records each node binary's SHA-256 and, in a --stamp
    build (--config=release), the source revision and dirty flag that
    tools/workspace_status.sh reports. A testonly bundle's manifest says
    `testonly = true`, and tools/deploy.sh install refuses it outside a
    Bazel test.

    Args:
      name: bundle target name.
      config: robot TOML label; its generated manifest must live beside it.
      **kwargs: passed to the bundle rule: nodes, the hardware node plus the
        manifest's NODES; config_files, its CONFIG_FILES; and, for a robot
        viewed with Studio, studio_bridge and studio_webroot (the bridge
        binary and the built site), which put Studio in the bundle; its
        run.sh then starts the bridge unless given --no-studio.
    """
    config_label = native.package_relative_label(config)
    manifest = config_label.same_package_label(
        config_label.name.removesuffix(".toml") + "_manifest.bzl",
    )
    caller_targets = list(kwargs.get("nodes", []))
    for key in ("hardware_node", "studio_bridge", "launcher"):
        if kwargs.get(key):
            caller_targets.append(kwargs[key])
    apparent_repos = _extract_apparent_repos(caller_targets)
    if "apparent_repos" in kwargs:
        apparent_repos.update(kwargs.pop("apparent_repos"))
    _talos_bundle(
        name = name,
        config = config,
        manifest = manifest,
        apparent_repos = apparent_repos,
        **kwargs
    )
