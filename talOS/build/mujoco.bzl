"""Bazel macro for building a MuJoCo simulation gateway binary.

See talOS/simulation/mujoco/README.md for the plugin contract.
"""

load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_python//python:defs.bzl", "py_test")

_GATEWAY_ENTRY = Label("//talOS/simulation/mujoco:gateway_entry.cc")
_GATEWAY_RUNNER = Label("//talOS/simulation/mujoco:gateway_runner")
_STEPPED_SIM = Label("//talOS/simulation/mujoco:stepped_sim")
_NO_GAME_RULES = Label("//talOS/simulation/mujoco:no_game_rules")
_RUNFILES = Label("@rules_cc//cc/runfiles")
_FIELD_GLB_PARITY_RUNNER = Label("//talOS/simulation/mujoco:field_glb_parity_test_runner")
_FIELD_GLB_PARITY_SCRIPT = Label("//talOS/build:run_field_glb_parity_test.py")
_PY_RUNFILES = Label("@rules_python//python/runfiles")

def _unique_labels(items):
    seen = {}
    labels = []
    for item in items:
        lbl = native.package_relative_label(item)
        if lbl not in seen:
            seen[lbl] = True
            labels.append(lbl)
    return labels

def talos_mujoco_gateway(
        name,
        rules = None,
        field_model = None,
        data = [],
        visibility = None,
        testonly = None,
        **kwargs):
    """Declares a MuJoCo simulation gateway `cc_binary`.

    The binary links `gateway_entry.cc` (compiled in the caller's package so
    `BAZEL_CURRENT_REPOSITORY` resolves the caller's Bzlmod repository),
    `//talOS/simulation/mujoco:gateway_runner`, and either `rules` (a
    `cc_library` defining `talos::simulation::mujoco::MakeGatewayGameRules`) or
    `//talOS/simulation/mujoco:no_game_rules`.

    Args:
      name: target name (typically "sim_gateway" to satisfy NAMING.md's label
        rule for `[robot] sim_gateway`).
      rules: optional `cc_library` target defining `MakeGatewayGameRules`.
      field_model: optional default field MJCF target bundled in runfiles and
        used when `[simulation.mujoco] field_model` is empty or omitted.
      data: additional runtime data dependencies.
      visibility: Bazel visibility list for the generated `cc_binary`.
      testonly: whether the generated `cc_binary` is testonly.
      **kwargs: forwarded to `cc_binary`.
    """
    target = str(native.package_relative_label(name))
    if target.startswith("@@//"):
        target = target[2:]

    local_defines = [
        'TALOS_MUJOCO_GATEWAY_TARGET=\\"%s\\"' % target,
    ]
    if field_model != None:
        local_defines.append(
            'TALOS_MUJOCO_DEFAULT_FIELD=\\"$(rlocationpath %s)\\"' % field_model,
        )
    caller_local_defines = kwargs.pop("local_defines", None)
    if caller_local_defines != None:
        if type(caller_local_defines) in ("list", "tuple"):
            local_defines = local_defines + list(caller_local_defines)
        else:
            local_defines = local_defines + caller_local_defines

    if type(data) in ("list", "tuple"):
        raw_data = ([field_model] if field_model != None else []) + list(data)
        all_data = _unique_labels(raw_data)
    elif field_model != None:
        all_data = [field_model] + data
    else:
        all_data = data

    rules_dep = rules if rules != None else _NO_GAME_RULES
    caller_deps = kwargs.pop("deps", [])
    if type(caller_deps) in ("list", "tuple"):
        deps = [_GATEWAY_RUNNER, rules_dep, _RUNFILES] + list(caller_deps)
    else:
        deps = [_GATEWAY_RUNNER, rules_dep, _RUNFILES] + caller_deps

    if visibility != None:
        kwargs["visibility"] = visibility
    if testonly != None:
        kwargs["testonly"] = testonly

    cc_binary(
        name = name,
        srcs = [_GATEWAY_ENTRY],
        data = all_data,
        local_defines = local_defines,
        deps = deps,
        **kwargs
    )

def talos_mujoco_stepped_sim(name, srcs, deps, rules = None, field_model = None, data = [], **kwargs):
    """Declares a robot's stepped simulator (talOS/simulation/mujoco/stepped_sim.h).

    Args:
      name: target name.
      srcs: the main() that lists the robot's nodes and calls RunSteppedSim,
        compiled with TALOS_MUJOCO_DEFAULT_FIELD, `field_model`'s runfile path.
      deps: the node libraries.
      rules: as talos_mujoco_gateway's.
      field_model: as talos_mujoco_gateway's.
      data: additional runtime data dependencies.
      **kwargs: forwarded to `cc_binary`.
    """
    field = "$(rlocationpath %s)" % field_model if field_model != None else ""
    cc_binary(
        name = name,
        testonly = True,
        srcs = srcs,
        data = data + ([field_model] if field_model != None else []),
        local_defines = ['TALOS_MUJOCO_DEFAULT_FIELD=\\"%s\\"' % field],
        deps = deps + [
            _STEPPED_SIM,
            rules if rules != None else _NO_GAME_RULES,
            _RUNFILES,
        ],
        **kwargs
    )

def talos_field_glb_parity_test(name, glb, xml, size = "small", **kwargs):
    """Verifies a generated field GLB against its compiled MuJoCo field MJCF.

    Args:
      name: test target name.
      glb: field glTF binary target (e.g. `:field.glb`).
      xml: field MuJoCo XML target (e.g. `:field.xml`).
      size: Bazel test size (default `"small"`).
      **kwargs: forwarded to `py_test`.
    """
    env = dict(kwargs.pop("env", {}))
    env.update({
        "FIELD_GLB": "$(rlocationpath %s)" % glb,
        "FIELD_XML": "$(rlocationpath %s)" % xml,
        "PARITY_RUNNER": "$(rlocationpath %s)" % _FIELD_GLB_PARITY_RUNNER,
    })
    py_test(
        name = name,
        size = size,
        srcs = [_FIELD_GLB_PARITY_SCRIPT],
        main = _FIELD_GLB_PARITY_SCRIPT,
        data = [glb, xml, _FIELD_GLB_PARITY_RUNNER],
        env = env,
        legacy_create_init = False,
        deps = [_PY_RUNFILES],
        **kwargs
    )
