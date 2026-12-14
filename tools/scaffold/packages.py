"""Pure in-memory package assembly for mechanism and estimator scaffolds."""

from .common import (
    PERIOD_US,
    bazel_list,
    cc_test_deps,
    fill,
    import_lines,
    includes,
    pascal,
)
from .templates_cpp import (
    CC_BUILD,
    CC_HEADER,
    CC_IMPL,
    CC_MAIN,
    CC_POSITION_HEADER,
    CC_POSITION_IMPL,
    CC_POSITION_RAW_HEADER,
    CC_POSITION_RAW_IMPL,
    CC_POSITION_RAW_TEST,
    CC_POSITION_TEST,
    CC_TEST,
)
from .templates_estimator import (
    CC_ESTIMATOR_FUSION_HINT,
    CC_ESTIMATOR_HEADER,
    CC_ESTIMATOR_IMPL,
    CC_ESTIMATOR_TEST,
    ESTIMATOR_DOC,
    ESTIMATOR_MESSAGES_BUILD,
    ESTIMATOR_TESTDATA_ROBOT,
    PY_ESTIMATOR_FUSION_HINT,
    PY_ESTIMATOR_NODE,
    PY_ESTIMATOR_TEST,
    STANDALONE_ESTIMATOR_DEFAULTS_TOML,
)
from .templates_py import (
    PY_BUILD,
    PY_NODE,
    PY_POSITION_NODE,
    PY_POSITION_RAW_NODE,
    PY_POSITION_RAW_TEST,
    PY_POSITION_TEST,
    PY_TEST,
)
from .templates_roller import (
    CC_ROLLER_HEADER,
    CC_ROLLER_IMPL,
    CC_ROLLER_TEST,
    CC_ROLLER_TESTDATA_SUBSYSTEM,
    PY_ROLLER_NODE,
    PY_ROLLER_TEST,
    PY_ROLLER_TESTDATA_ROBOT,
    ROLLER_FBS,
    STANDALONE_ROLLER_DEFAULTS_TOML,
)
from .templates_toml import (
    CC_POSITION_RAW_TESTDATA_SUBSYSTEM,
    CC_POSITION_TESTDATA_SUBSYSTEM,
    CC_TESTDATA_NEIGHBOR,
    CC_TESTDATA_ROBOT,
    CC_TESTDATA_SUBSYSTEM,
    FBS,
    MESSAGES_BUILD,
    POSITION_FBS,
    POSITION_RAW_FBS,
    PY_POSITION_RAW_TESTDATA_ROBOT,
    PY_POSITION_TESTDATA_ROBOT,
    PY_TESTDATA_ROBOT,
    STANDALONE_DEFAULTS_TOML,
    STANDALONE_MODULE,
    STANDALONE_POSITION_DEFAULTS_TOML,
    STANDALONE_POSITION_RAW_DEFAULTS_TOML,
)


def estimator_fixtures(name):
    """Collision-free camera and chassis fixture names for estimator tests."""
    return {
        "CAMERA_A": "left_camera" if name == "front_camera" else "front_camera",
        "CAMERA_B": "right_camera" if name == "back_camera" else "back_camera",
        "UNLISTED_CAMERA": (
            "top_camera" if name == "side_camera" else "side_camera"
        ),
        "CHASSIS": "base_chassis" if name == "chassis" else "chassis",
    }


def neighbor_of(name):
    """The test robot's other subsystem: any name but the package's."""
    return "bystander" if name == "neighbor" else "neighbor"


def _cc_test_includes(name, *, with_devices=True):
    paths = [
        "rules_cc/cc/runfiles/runfiles.h",
        f"{name}/{name}.h",
        f"{name}/topics.h",
        "talOS/devices/testing.h",
        "talOS/node/allocation_probe.h",
        "talOS/node/testing.h",
    ]
    if with_devices:
        paths.append("talOS/devices/devices.h")
    return paths


def _cc_package(values, messages, *, hdr_tpl, impl_tpl, test_tpl,
                hdr_includes, lib_deps, data, test_includes,
                extra_hdr_values=None):
    """Assemble the common C++ node package files (BUILD, .h, .cc, _main, test)."""
    name, talos = values["NAME"], values["TALOS"]
    hdr_values = {**values, **(extra_hdr_values or {})}
    return {
        "BUILD": fill(
            CC_BUILD, MESSAGES=messages, DATA=bazel_list(data),
            LIB_DEPS=bazel_list(lib_deps),
            TEST_DEPS=bazel_list(cc_test_deps(name, talos)), **values),
        f"{name}.h": fill(
            hdr_tpl, INCLUDES=includes(hdr_includes), **hdr_values),
        f"{name}.cc": fill(
            impl_tpl, INCLUDES=includes([f"{name}/topics.h"]), **values),
        f"{name}_main.cc": fill(CC_MAIN, **values),
        "node_test.cc": fill(
            test_tpl, INCLUDES=includes(test_includes), **values),
    }


def _cc_mechanism_testdata(values, subsystem_tpl):
    """Assemble the 3-file C++ mechanism testdata tree and its Bazel data list."""
    name, neighbor = values["NAME"], values["NEIGHBOR"]
    data = ["testdata/robot.toml", f"testdata/{name}.toml",
            f"testdata/{neighbor}.toml"]
    files = {
        "testdata/robot.toml": fill(CC_TESTDATA_ROBOT, **values),
        f"testdata/{name}.toml": fill(subsystem_tpl, **values),
        f"testdata/{neighbor}.toml": fill(CC_TESTDATA_NEIGHBOR, **values),
    }
    return data, files


def _py_message_imports(name, pascal_name, types, extra=None):
    """Build the {module: symbol} import map for generated FlatBuffers types."""
    imports = {name: "topics"}
    for suffix in types:
        symbol = f"{pascal_name}{suffix}"
        imports[f"{name}.{symbol}"] = symbol
    if extra:
        imports.update(extra)
    return imports


def _py_package(values, messages, *, node_tpl, test_tpl, test_imports,
                node_deps, test_deps, testdata_tpl=None, node_imports=None,
                extra_node_values=None):
    """Assemble the common Python node package files (BUILD, .py, test, data)."""
    name = values["NAME"]
    node_values = {**values, **(extra_node_values or {})}
    if node_imports is not None:
        node_values["FROM_IMPORTS"] = import_lines(node_imports)
    files = {
        "BUILD": fill(
            PY_BUILD, MESSAGES=messages,
            DATA=bazel_list([f"{name}.py", "testdata/robot.toml"]),
            NODE_DEPS=node_deps, TEST_DEPS=bazel_list(test_deps), **values),
        f"{name}.py": fill(node_tpl, **node_values),
        "node_test.py": fill(
            test_tpl, FROM_IMPORTS=import_lines(test_imports), **values),
    }
    if testdata_tpl is not None:
        files["testdata/robot.toml"] = fill(testdata_tpl, **values)
    return files


def estimator_files(name, lang, talos=""):
    """{relative path: content} of an estimator package."""
    values = dict(NAME=name, PASCAL=pascal(name), PERIOD=PERIOD_US,
                  TALOS=talos, **estimator_fixtures(name))
    fusion_hint = fill(
        CC_ESTIMATOR_FUSION_HINT if lang == "cpp" else PY_ESTIMATOR_FUSION_HINT,
        **values,
    )
    doc = fill(ESTIMATOR_DOC, FUSION_HINT=fusion_hint, **values)
    messages = fill(ESTIMATOR_MESSAGES_BUILD, **values)
    files = {"testdata/robot.toml": fill(ESTIMATOR_TESTDATA_ROBOT, **values)}
    if lang == "cpp":
        # The node reads no devices; only its test drives SimHardware.
        files.update(_cc_package(
            values, messages,
            hdr_tpl=CC_ESTIMATOR_HEADER, impl_tpl=CC_ESTIMATOR_IMPL,
            test_tpl=CC_ESTIMATOR_TEST,
            hdr_includes=["geometry/geometry_generated.h", "talOS/node/node.h"],
            lib_deps=[":messages", f"{talos}//talOS/node"],
            data=["testdata/robot.toml"],
            test_includes=_cc_test_includes(name, with_devices=False),
            extra_hdr_values={
                "DOC": "\n".join("// " + line for line in doc.splitlines()),
            },
        ))
    else:
        test_imports = {
            name: "topics",
            "geometry.PoseEstimate": "PoseEstimate",
            "geometry.PoseObservation": "PoseObservation",
            "talos.testing": "Sim, SimHardware",
        }
        files.update(_py_package(
            values, messages,
            node_tpl=PY_ESTIMATOR_NODE, test_tpl=PY_ESTIMATOR_TEST,
            test_imports=test_imports,
            node_deps='[":messages_py"]',
            test_deps=[":messages_py", f"{talos}//talOS/python:testing"],
            extra_node_values={"DOC": doc},
        ))
    return files


# ---------------------------------------------------------------- generation


def package_files(name, lang, standalone=False, kind="velocity", raw=False,
                  talos=""):
    """{relative path: content} of the new package. `raw`: a position node
    that writes out its own homing and limits instead of using
    talOS/mechanisms. `talos`: the label prefix of the talOS module, `@talos`
    in a repository that depends on it (standalone always), empty in talOS."""
    effective_talos = "@talos" if standalone else talos
    values = dict(NAME=name, PASCAL=pascal(name), PERIOD=PERIOD_US)
    if kind == "estimator":
        files = estimator_files(name, lang, effective_talos)
    elif kind == "roller":
        files = roller_files(name, lang, effective_talos)
    else:
        files = mechanism_files(name, lang, kind, raw, effective_talos)
    if standalone:
        # The repo root is the package, so defaults.toml is exported after
        # the loads.
        loads, _, rest = files["BUILD"].partition("\n\n")
        files["BUILD"] = (loads + '\n\nexports_files(["defaults.toml"])\n\n'
                          + rest)
        extra_deps = (
            'bazel_dep(name = "rules_cc", version = "0.2.22")\n'
            'bazel_dep(name = "googletest", version = "1.17.0.bcr.2")\n'
            if lang == "cpp" else
            'bazel_dep(name = "rules_python", version = "2.0.1")\n'
            '\n'
            'python = use_extension("@rules_python//python/extensions:python.bzl", "python")\n'
            'python.toolchain(\n'
            '    is_default = True,\n'
            '    python_version = "3.11",\n'
            ')\n'
        )
        files["MODULE.bazel"] = fill(
            STANDALONE_MODULE, EXTRA_DEPS=extra_deps, **values)
        files["defaults.toml"] = fill(
            STANDALONE_POSITION_RAW_DEFAULTS_TOML if raw else {
                "velocity": STANDALONE_DEFAULTS_TOML,
                "position": STANDALONE_POSITION_DEFAULTS_TOML,
                "roller": STANDALONE_ROLLER_DEFAULTS_TOML,
                "estimator": STANDALONE_ESTIMATOR_DEFAULTS_TOML,
            }[kind], **values)
    return files


def roller_files(name, lang, talos=""):
    """{relative path: content} of a RollerWithSensor package."""
    pascal_name = pascal(name)
    values = dict(NAME=name, PASCAL=pascal_name, PERIOD=PERIOD_US,
                  NEIGHBOR=neighbor_of(name), TALOS=talos)
    messages = fill(MESSAGES_BUILD, **values)
    files = {f"{name}_message.fbs": fill(ROLLER_FBS, **values)}
    if lang == "cpp":
        data, testdata = _cc_mechanism_testdata(
            values, CC_ROLLER_TESTDATA_SUBSYSTEM)
        files.update(_cc_package(
            values, messages,
            hdr_tpl=CC_ROLLER_HEADER, impl_tpl=CC_ROLLER_IMPL,
            test_tpl=CC_ROLLER_TEST,
            hdr_includes=[f"{name}/{name}_message_generated.h",
                          "talOS/devices/devices.h",
                          "talOS/mechanisms/roller_with_sensor.h",
                          "talOS/node/node.h"],
            lib_deps=[":messages", f"{talos}//talOS/devices",
                      f"{talos}//talOS/mechanisms", f"{talos}//talOS/node"],
            data=data,
            test_includes=_cc_test_includes(name),
        ))
        files.update(testdata)
    else:
        msg_types = ("Command", "Phase", "State", "Target")
        node_imports = _py_message_imports(
            name, pascal_name, msg_types,
            {"talos.mechanisms": "RollerCommand, RollerPhase, RollerWithSensor"})
        test_imports = _py_message_imports(
            name, pascal_name, msg_types,
            {"talos.testing": "Sim, SimHardware"})
        files.update(_py_package(
            values, messages,
            node_tpl=PY_ROLLER_NODE, test_tpl=PY_ROLLER_TEST,
            node_imports=node_imports, test_imports=test_imports,
            node_deps=bazel_list(
                [":messages_py", f"{talos}//talOS/python:mechanisms"]),
            test_deps=[":messages_py", f"{talos}//talOS/python:mechanisms",
                       f"{talos}//talOS/python:testing"],
            testdata_tpl=PY_ROLLER_TESTDATA_ROBOT,
        ))
    return files


def mechanism_files(name, lang, kind, raw=False, talos=""):
    """{relative path: content} of a one-motor velocity/position package;
    `raw`: package_files'."""
    pascal_name = pascal(name)
    values = dict(NAME=name, PASCAL=pascal_name, PERIOD=PERIOD_US,
                  NEIGHBOR=neighbor_of(name), TALOS=talos)
    messages = fill(MESSAGES_BUILD, **values)
    variant = ("position_raw" if (kind == "position" and raw) else kind)
    fbs_tpl = {
        "velocity": FBS,
        "position": POSITION_FBS,
        "position_raw": POSITION_RAW_FBS,
    }[variant]
    files = {f"{name}_message.fbs": fill(fbs_tpl, **values)}
    if lang == "cpp":
        hdr_tpl, impl_tpl, test_tpl, sub_tpl = {
            "velocity": (CC_HEADER, CC_IMPL, CC_TEST, CC_TESTDATA_SUBSYSTEM),
            "position": (CC_POSITION_HEADER, CC_POSITION_IMPL,
                         CC_POSITION_TEST, CC_POSITION_TESTDATA_SUBSYSTEM),
            "position_raw": (CC_POSITION_RAW_HEADER, CC_POSITION_RAW_IMPL,
                             CC_POSITION_RAW_TEST,
                             CC_POSITION_RAW_TESTDATA_SUBSYSTEM),
        }[variant]
        hdr_includes = [f"{name}/{name}_message_generated.h",
                        "talOS/devices/devices.h", "talOS/node/node.h"]
        lib_deps = [":messages", f"{talos}//talOS/devices",
                    f"{talos}//talOS/node"]
        if variant == "position":
            hdr_includes.append("talOS/mechanisms/position_mechanism.h")
            lib_deps.append(f"{talos}//talOS/mechanisms")
        data, testdata = _cc_mechanism_testdata(values, sub_tpl)
        files.update(_cc_package(
            values, messages,
            hdr_tpl=hdr_tpl, impl_tpl=impl_tpl, test_tpl=test_tpl,
            hdr_includes=hdr_includes, lib_deps=lib_deps, data=data,
            test_includes=_cc_test_includes(name),
        ))
        files.update(testdata)
    else:
        node_tpl, test_tpl, testdata_tpl = {
            "velocity": (PY_NODE, PY_TEST, PY_TESTDATA_ROBOT),
            "position": (PY_POSITION_NODE, PY_POSITION_TEST,
                         PY_POSITION_TESTDATA_ROBOT),
            "position_raw": (PY_POSITION_RAW_NODE, PY_POSITION_RAW_TEST,
                             PY_POSITION_RAW_TESTDATA_ROBOT),
        }[variant]
        msg_types = (("Homing", "State", "Target")
                     if kind == "position" else ("State", "Target"))
        test_imports = _py_message_imports(
            name, pascal_name, msg_types,
            {"talos.testing": "Sim, SimHardware"})
        node_imports = None
        if variant == "position":
            node_imports = _py_message_imports(
                name, pascal_name, msg_types,
                {"talos.mechanisms": "PositionMechanism, PositionPhase"})
        elif variant == "position_raw":
            node_imports = _py_message_imports(name, pascal_name, msg_types)
        py_test_deps = [":messages_py", f"{talos}//talOS/python:testing"]
        if variant == "position":
            py_node_deps = bazel_list(
                [":messages_py", f"{talos}//talOS/python:mechanisms"])
            py_test_deps.append(f"{talos}//talOS/python:mechanisms")
        else:
            py_node_deps = '[":messages_py"]'
        files.update(_py_package(
            values, messages,
            node_tpl=node_tpl, test_tpl=test_tpl,
            node_imports=node_imports, test_imports=test_imports,
            node_deps=py_node_deps, test_deps=py_test_deps,
            testdata_tpl=testdata_tpl,
        ))
    return files
