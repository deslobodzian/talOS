"""Graph-test, simulation, and robot umbrella macros for talOS."""

load("@rules_python//python:defs.bzl", "py_binary", "py_test")
load(":bundle.bzl", "DEFAULT_HARDWARE_NODE", "talos_bundle", "talos_config_sources")

# The launcher and the runner that starts it from a runfiles tree
# (launcher_runner.py), shared by talos_graph_test and talos_sim.
_LAUNCHER = Label("//talOS/launcher:launcher")
_LAUNCHER_RUNNER = Label("//talOS/build:launcher_runner.py")

# talos_sim_test's check and what it judges a session with.
_SIM_CHECK = Label("//talOS/build:sim_check.py")
_LOG_DUMP = Label("//talOS/launcher:log_dump")
_SESSION_REPORT = Label("//talOS/launcher:session_report")
_REGISTRY_UNLINK = Label("//talOS/build:registry_unlink")

def _heredoc_genrule(name, out, content):
    native.genrule(
        name = name,
        outs = [out],
        cmd = "cat << 'EOF' > $@\n" + content + "EOF\n",
        visibility = ["//visibility:private"],
    )

def _unique_labels(items):
    seen = {}
    labels = []
    for item in items:
        lbl = native.package_relative_label(item)
        if lbl not in seen:
            seen[lbl] = True
            labels.append(lbl)
    return labels

def _launcher_runner_programs(nodes, hardware_node = None):
    """The programs in the runner's runfiles: launcher, hardware node, nodes."""
    hw = hardware_node if hardware_node != None else DEFAULT_HARDWARE_NODE
    return _unique_labels([_LAUNCHER, hw] + list(nodes))

def _launcher_runner_data(config, nodes, data, hardware_node = None):
    """The runner's runfiles: config, launcher, hardware node, nodes, data."""
    return _unique_labels([config] + _launcher_runner_programs(nodes, hardware_node) + list(data))

def _rlocation(label):
    """`label`'s runfiles path, as $(rlocationpath) would expand it."""
    return "/".join([label.repo_name or "_main"] + ([label.package] if label.package else []) + [label.name])

def _launcher_runner_args(config):
    return [
        "--launcher",
        "$(rlocationpath %s)" % _LAUNCHER,
        "--config",
        "$(rlocationpath %s)" % native.package_relative_label(config),
    ]

def talos_graph_test(
        name,
        config,
        nodes,
        data = [],
        hardware_node = None,
        **kwargs):
    """Probes every node in `config` with `launcher --describe-only` and lints the graph.

    The graph must list the hardware node and one node per entry of `nodes`,
    each of them described. The config must be in the main repository; talOS
    may be the main repository or a dependency (@talos). Analysis fails, as
    talos_sim's does, on a config or config file that is not a source file,
    and so does the build on a `.toml` in a generated directory of its
    runfiles.

    Args:
      name: test target name.
      config: the robot.toml file or label.
      nodes: the node binaries `config` names: the NODES of its generated manifest.
      data: every file `config` reads besides itself: the manifest's CONFIG_FILES.
      hardware_node: optional label of the `[robot] hardware_node` binary
        (defaults to `//talOS/bridge:hardware_node`). Pass this when the config
        overrides `[robot] hardware_node` so `expected_nodes` and runfiles stay
        accurate.
      **kwargs: passed to py_test.
    """

    # The roster is the hardware node and one node per NODES entry: a binary
    # registers under one name and the launcher refuses two nodes of one name,
    # so no two subsystems of a passing graph share an entry.
    hw = hardware_node if hardware_node != None else DEFAULT_HARDWARE_NODE
    expected_nodes = len({
        native.package_relative_label(item): True
        for item in [hw] + list(nodes)
    })
    size = kwargs.pop("size", "small")
    py_test(
        name = name,
        size = size,
        srcs = [_LAUNCHER_RUNNER],
        main = _LAUNCHER_RUNNER,
        args = _launcher_runner_args(config) + ["--graph-nodes", str(expected_nodes)],
        data = _launcher_runner_data(config, nodes, data, hardware_node = hw) + [
            talos_config_sources(
                name,
                "talos_graph_test",
                config,
                data,
                _launcher_runner_programs(nodes, hw),
                kwargs,
                testonly = True,
            ),
        ],
        legacy_create_init = False,
        deps = [Label("@rules_python//python/runfiles")],
        **kwargs
    )

def talos_sim(
        name,
        config,
        nodes,
        data = [],
        hardware_node = None,
        **kwargs):
    """Runs `config` in simulation: `bazel run :<name> -- [launcher args]`.

    An executable whose runfiles hold the launcher, the hardware node, every
    node and `data`. It runs `launcher --config <config> --sim
    --start-sim-gateway --sim-gateway-arg --physics` and then the arguments
    given after `--` (`--duration-s 3`, `--sim-gateway-arg --mode-schedule
    --sim-gateway-arg ...`, `--start-studio-bridge`), and exits with the
    launcher's status. A relative `--output-dir` is taken from where
    `bazel run` was invoked. Nothing is copied per run.

    Analysis fails, naming the file, when `config` is not a source file of
    the repository, or when a `.toml` file a `data` target, a node, the
    hardware node or the launcher provides or carries in its runfiles is
    not (tools/check_commissioning.py judges only committed configs,
    RULES.md 4); their other files (the programs, the simulator, Studio's
    pages) may be built. A generated directory among them, whose files
    analysis cannot see, is looked into by a build step
    (config_directory_check.sh) that fails, naming the file and the target
    that brought it, on a file named `*.toml` in any case.

    Args:
      name: target name.
      config: the robot.toml file or label, in the main repository.
      nodes: the node binaries `config` names: the NODES of its generated manifest.
      data: every other file the session reads: the manifest's CONFIG_FILES
        and the simulator the config's [robot] sim_gateway names.
      hardware_node: optional label of the `[robot] hardware_node` binary
        (defaults to `//talOS/bridge:hardware_node`).
      **kwargs: passed to py_binary.
    """

    # `bazel run` applies a py_binary's `args`, but a test that runs the
    # binary from its runfiles does not, so a generated main holds them.
    main_py = name + "_sim.py"
    runner_args = [
        "--launcher",
        _rlocation(_LAUNCHER),
        "--config",
        _rlocation(native.package_relative_label(config)),
        "--sim",
        "--",
    ]
    _heredoc_genrule(name + "_main_gen", main_py, "\n".join([
        "import importlib.util",
        "import sys",
        "",
        "from python.runfiles import runfiles",
        "",
        "path = runfiles.Create().Rlocation(%r, source_repo=\"\")" % _rlocation(_LAUNCHER_RUNNER),
        "spec = importlib.util.spec_from_file_location(\"launcher_runner\", path)",
        "runner = importlib.util.module_from_spec(spec)",
        "spec.loader.exec_module(runner)",
        "sys.exit(runner.main(%r + sys.argv[1:]))" % runner_args,
        "",
    ]))
    py_binary(
        name = name,
        srcs = [main_py],
        main = main_py,
        data = _launcher_runner_data(config, nodes, data, hardware_node = hardware_node) + [
            _LAUNCHER_RUNNER,
            talos_config_sources(
                name,
                "talos_sim",
                config,
                data,
                _launcher_runner_programs(nodes, hardware_node),
                kwargs,
                testonly = kwargs.get("testonly", False),
            ),
        ],
        legacy_create_init = False,
        deps = [Label("@rules_python//python/runfiles")],
        **kwargs
    )

def talos_sim_test(name, sim, settle_s = 1, studio = False, **kwargs):
    """Runs the talos_sim target `sim` until it is up, stops it and judges its session.

    The session runs until the bridge has accepted a State from the
    simulator and every member's loop has started (however long the members
    take to construct), then `settle_s` more, and is then stopped in order
    with SIGINT. The test fails unless that happens before a bound derived
    from Bazel's timeout (a hang, stopped with every process it started and
    reported with its output); the launch runs until stopped and exits 0;
    every member of the session's manifest ran exactly once and exited with
    code 0 and no signal; the session holds the simulator and a node besides
    it and the hardware bridge; and the bridge received State (session_report's
    "controller link" verdict). When `studio` is True, the session also starts
    Studio's bridge on an ephemeral HTTP port (`--start-studio-bridge
    --studio-http-port 0`), waits for it to bind its port and settle past the
    launcher's settle interval, and fails unless `studio_bridge` appears in the
    manifest with a valid `http_port`, 1 clean run (`exit_code == 0`,
    `exit_signal == 0`), `restart_count == 0`, and `recorder_failed == False`.
    The check is talOS/build/sim_check.py.

    Tagged `e2e` (it runs the whole config) and `cpu:4` (reserves four cores
    for the multi-process session while allowing port- and namespace-isolated
    tests to run in parallel; callers passing an explicit `cpu:*` or
    `exclusive` tag override the `cpu:4` default), as Bazel's `medium` size
    (its `moderate` timeout) unless given.

    Args:
      name: test target name.
      sim: the label of a talos_sim target.
      settle_s: seconds the session runs once it is up, before the stop: a
        member that fails soon after starting fails the test. It does not
        bound startup. A value leaving less than 10 s of the timeout for
        startup, after 45 s for the stop, fails the test before it starts.
      studio: whether to start and verify the supervised Studio bridge
        (`--studio-bridge`).
      **kwargs: passed to py_test.
    """
    sim_label = native.package_relative_label(sim)
    tags = list(kwargs.pop("tags", []))
    has_resource_tag = False
    for tag in tags:
        if tag == "exclusive" or tag.startswith("cpu:"):
            has_resource_tag = True
    default_tags = ["e2e"] if has_resource_tag else ["e2e", "cpu:4"]
    args = [
        "--sim",
        "$(rlocationpath %s)" % sim_label,
        "--settle-s",
        str(settle_s),
        "--log-dump",
        "$(rlocationpath %s)" % _LOG_DUMP,
        "--session-report",
        _rlocation(_SESSION_REPORT.same_package_label("session_report.py")),
        "--registry-unlink",
        "$(rlocationpath %s)" % _REGISTRY_UNLINK,
    ]
    if studio:
        args.append("--studio-bridge")
    py_test(
        name = name,
        size = kwargs.pop("size", "medium"),
        srcs = [_SIM_CHECK],
        main = _SIM_CHECK,
        args = args,
        data = [sim_label, _LOG_DUMP, _SESSION_REPORT, _REGISTRY_UNLINK],
        legacy_create_init = False,
        # Avoid PyCompile action-key collisions on shared sim_check.py when
        # resource tags (cpu:4) differ from other targets referencing it.
        precompile = "disabled",
        tags = tags + [tag for tag in default_tags if tag not in tags],
        deps = [Label("@rules_python//python/runfiles")],
        **kwargs
    )

def talos_robot(
        name,
        config,
        nodes,
        config_files = [],
        hardware_node = None,
        sim_data = [],
        studio_bridge = None,
        studio_webroot = None,
        graph_test_tags = None,
        sim_tags = None,
        bundle_tags = None,
        visibility = None,
        testonly = None):
    """Wires a robot's bundle, graph test, and simulation runner from one call.

    Declares three targets derived from `name`:
      :<name>_bundle      talos_bundle carrying `hardware_node` + `nodes`,
                          `config_files`, and optional Studio bridge/webroot.
      :<name>_graph_test  talos_graph_test probing every node in `config`.
      :<name>_sim         talos_sim runnable with `config_files`, `sim_data`,
                          and any configured Studio bridge/webroot.

    Args:
      name: robot target prefix (e.g. `"robot"` -> `:robot_bundle`,
        `:robot_graph_test`, `:robot_sim`).
      config: robot TOML file or label; its generated manifest must live
        beside it.
      nodes: subsystem node targets from the config's manifest (`NODES`).
        `hardware_node` is prepended automatically to the bundle if absent.
      config_files: additional config files from the manifest (`CONFIG_FILES`).
      hardware_node: optional label overriding `[robot] hardware_node`
        (defaults to `//talOS/bridge:hardware_node`).
      sim_data: extra runtime targets needed only in simulation (such as the
        `sim_gateway` binary).
      studio_bridge: optional Studio bridge binary; set together with
        `studio_webroot`.
      studio_webroot: optional built Studio webroot; set together with
        `studio_bridge`.
      graph_test_tags: optional tag list passed to `talos_graph_test`.
      sim_tags: optional tag list passed to `talos_sim`.
      bundle_tags: optional tag list passed to `talos_bundle`.
      visibility: optional visibility passed to the declared targets.
      testonly: optional testonly flag passed to the declared targets.
    """
    hw = hardware_node if hardware_node != None else DEFAULT_HARDWARE_NODE
    hw_label = native.package_relative_label(hw)
    node_labels = {native.package_relative_label(item): True for item in nodes}
    bundle_nodes = list(nodes)
    if hw_label not in node_labels:
        bundle_nodes = [hw] + bundle_nodes

    common = {}
    if visibility != None:
        common["visibility"] = visibility
    if testonly != None:
        common["testonly"] = testonly

    bundle_kwargs = dict(common)
    if bundle_tags != None:
        bundle_kwargs["tags"] = bundle_tags
    if studio_bridge != None:
        bundle_kwargs["studio_bridge"] = studio_bridge
    if studio_webroot != None:
        bundle_kwargs["studio_webroot"] = studio_webroot

    talos_bundle(
        name = name + "_bundle",
        config = config,
        nodes = bundle_nodes,
        config_files = config_files,
        **bundle_kwargs
    )

    graph_kwargs = dict(common)
    if graph_test_tags != None:
        graph_kwargs["tags"] = graph_test_tags

    talos_graph_test(
        name = name + "_graph_test",
        config = config,
        nodes = nodes,
        data = config_files,
        hardware_node = hardware_node,
        **graph_kwargs
    )

    sim_extra = list(sim_data)
    if studio_bridge != None:
        sim_extra.append(studio_bridge)
    if studio_webroot != None:
        sim_extra.append(studio_webroot)

    sim_kwargs = dict(common)
    if sim_tags != None:
        sim_kwargs["tags"] = sim_tags

    talos_sim(
        name = name + "_sim",
        config = config,
        nodes = nodes,
        data = list(config_files) + sim_extra,
        hardware_node = hardware_node,
        **sim_kwargs
    )
