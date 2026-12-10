"""Pure in-memory package assembly for mechanism and estimator scaffolds."""

from .common import (
    PERIOD_US,
    bazel_list,
    cc_test_deps,
    edited,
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
    CC_POSITION_FIXTURE,
    CC_POSITION_HEADER,
    CC_POSITION_IMPL,
    CC_POSITION_PARAMETERS,
    CC_POSITION_RAW_HEADER,
    CC_POSITION_RAW_IMPL,
    CC_POSITION_RAW_TESTS,
    CC_POSITION_TESTS,
    CC_TEST,
    NAMESPACE_END,
)
from .templates_estimator import (
    CC_ESTIMATOR_HEADER,
    CC_ESTIMATOR_IMPL,
    CC_ESTIMATOR_TEST,
    ESTIMATOR_DOC,
    ESTIMATOR_MESSAGES_BUILD,
    ESTIMATOR_TESTDATA_ROBOT,
    PY_ESTIMATOR_NODE,
    PY_ESTIMATOR_TEST,
    STANDALONE_ESTIMATOR_DEFAULTS_TOML,
)
from .templates_py import (
    PY_BUILD,
    PY_NODE,
    PY_POSITION_NODE,
    PY_POSITION_PARAMETERS,
    PY_POSITION_RAW_NODE,
    PY_POSITION_RAW_TESTS,
    PY_POSITION_TESTS,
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


def estimator_files(name, lang, talos=""):
    """{relative path: content} of an estimator package."""
    values = dict(NAME=name, PASCAL=pascal(name), PERIOD=PERIOD_US,
                  TALOS=talos, **estimator_fixtures(name))
    doc = fill(ESTIMATOR_DOC, **values)
    messages = fill(ESTIMATOR_MESSAGES_BUILD, **values)
    files = {"testdata/robot.toml": fill(ESTIMATOR_TESTDATA_ROBOT, **values)}
    if lang == "cpp":
        hdr_includes = ["geometry/geometry_generated.h", "talOS/node/node.h"]
        impl_includes = [f"{name}/topics.h"]
        test_includes = ["rules_cc/cc/runfiles/runfiles.h",
                         f"{name}/{name}.h", f"{name}/topics.h",
                         "talOS/devices/testing.h",
                         "talOS/node/allocation_probe.h",
                         "talOS/node/testing.h"]
        # The node reads no devices; only its test drives SimHardware.
        lib_deps = [":messages", f"{talos}//talOS/node"]
        build = fill(CC_BUILD, MESSAGES=messages,
                     DATA=bazel_list(["testdata/robot.toml"]),
                     LIB_DEPS=bazel_list(lib_deps),
                     TEST_DEPS=bazel_list(cc_test_deps(name, talos)),
                     **values)
        files.update({
            "BUILD": build,
            f"{name}.h": fill(CC_ESTIMATOR_HEADER,
                              INCLUDES=includes(hdr_includes),
                              DOC="\n".join("// " + line for line in
                                            doc.splitlines()), **values),
            f"{name}.cc": fill(CC_ESTIMATOR_IMPL,
                               INCLUDES=includes(impl_includes), **values),
            f"{name}_main.cc": fill(CC_MAIN, **values),
            "node_test.cc": fill(CC_ESTIMATOR_TEST,
                                 INCLUDES=includes(test_includes), **values),
        })
    else:
        imports = {
            name: "topics",
            "geometry.PoseEstimate": "PoseEstimate",
            "geometry.PoseObservation": "PoseObservation",
            "talos.testing": "Sim, SimHardware",
        }
        test_deps = [":messages_py", f"{talos}//talOS/python:testing"]
        files.update({
            "BUILD": fill(PY_BUILD, MESSAGES=messages,
                          DATA=bazel_list([f"{name}.py",
                                           "testdata/robot.toml"]),
                          NODE_DEPS='[":messages_py"]',
                          TEST_DEPS=bazel_list(test_deps),
                          **values),
            f"{name}.py": fill(PY_ESTIMATOR_NODE, DOC=doc, **values),
            "node_test.py": fill(PY_ESTIMATOR_TEST,
                                 FROM_IMPORTS=import_lines(imports),
                                 **values),
        })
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


def neighbor_of(name):
    """The test robot's other subsystem: any name but the package's."""
    return "bystander" if name == "neighbor" else "neighbor"


def roller_files(name, lang, talos=""):
    """{relative path: content} of a RollerWithSensor package."""
    pascal_name = pascal(name)
    values = dict(NAME=name, PASCAL=pascal_name, PERIOD=PERIOD_US,
                  NEIGHBOR=neighbor_of(name), TALOS=talos)
    messages = fill(MESSAGES_BUILD, **values)
    files = {f"{name}_message.fbs": fill(ROLLER_FBS, **values)}
    if lang == "cpp":
        hdr_includes = [f"{name}/{name}_message_generated.h",
                        "talOS/devices/devices.h",
                        "talOS/mechanisms/roller_with_sensor.h",
                        "talOS/node/node.h"]
        impl_includes = [f"{name}/topics.h"]
        test_includes = ["rules_cc/cc/runfiles/runfiles.h",
                         f"{name}/{name}.h", f"{name}/topics.h",
                         "talOS/devices/devices.h",
                         "talOS/devices/testing.h",
                         "talOS/node/allocation_probe.h",
                         "talOS/node/testing.h"]
        neighbor = values["NEIGHBOR"]
        data = ["testdata/robot.toml", f"testdata/{name}.toml",
                f"testdata/{neighbor}.toml"]
        lib_deps = [":messages", f"{talos}//talOS/devices",
                    f"{talos}//talOS/mechanisms", f"{talos}//talOS/node"]
        build = fill(CC_BUILD, MESSAGES=messages,
                     DATA=bazel_list(data),
                     LIB_DEPS=bazel_list(lib_deps),
                     TEST_DEPS=bazel_list(cc_test_deps(name, talos)),
                     **values)
        files.update({
            "BUILD": build,
            f"{name}.h": fill(CC_ROLLER_HEADER,
                              INCLUDES=includes(hdr_includes), **values),
            f"{name}.cc": fill(CC_ROLLER_IMPL,
                               INCLUDES=includes(impl_includes), **values),
            f"{name}_main.cc": fill(CC_MAIN, **values),
            "node_test.cc": fill(CC_ROLLER_TEST,
                                 INCLUDES=includes(test_includes), **values),
            "testdata/robot.toml": fill(CC_TESTDATA_ROBOT, **values),
            f"testdata/{name}.toml": fill(CC_ROLLER_TESTDATA_SUBSYSTEM,
                                          **values),
            f"testdata/{neighbor}.toml": fill(CC_TESTDATA_NEIGHBOR, **values),
        })
    else:
        data = [f"{name}.py", "testdata/robot.toml"]
        node_imports = {
            name: "topics",
            f"{name}.{pascal_name}Command": f"{pascal_name}Command",
            f"{name}.{pascal_name}Phase": f"{pascal_name}Phase",
            f"{name}.{pascal_name}State": f"{pascal_name}State",
            f"{name}.{pascal_name}Target": f"{pascal_name}Target",
            "talos.mechanisms": "RollerCommand, RollerPhase, RollerWithSensor",
        }
        test_imports = {
            name: "topics",
            f"{name}.{pascal_name}Command": f"{pascal_name}Command",
            f"{name}.{pascal_name}Phase": f"{pascal_name}Phase",
            f"{name}.{pascal_name}State": f"{pascal_name}State",
            f"{name}.{pascal_name}Target": f"{pascal_name}Target",
            "talos.testing": "Sim, SimHardware",
        }
        py_node_deps = bazel_list(
            [":messages_py", f"{talos}//talOS/python:mechanisms"])
        py_test_deps = [":messages_py", f"{talos}//talOS/python:mechanisms",
                        f"{talos}//talOS/python:testing"]
        files.update({
            "BUILD": fill(PY_BUILD, MESSAGES=messages,
                          DATA=bazel_list(data),
                          NODE_DEPS=py_node_deps,
                          TEST_DEPS=bazel_list(py_test_deps), **values),
            f"{name}.py": fill(PY_ROLLER_NODE,
                               FROM_IMPORTS=import_lines(node_imports),
                               **values),
            "node_test.py": fill(PY_ROLLER_TEST,
                                 FROM_IMPORTS=import_lines(test_imports),
                                 **values),
            "testdata/robot.toml": fill(PY_ROLLER_TESTDATA_ROBOT, **values),
        })
    return files


def mechanism_files(name, lang, kind, raw=False, talos=""):
    """{relative path: content} of a one-motor velocity/position package;
    `raw`: package_files'."""
    values = dict(NAME=name, PASCAL=pascal(name), PERIOD=PERIOD_US,
                  NEIGHBOR=neighbor_of(name), TALOS=talos)
    messages = fill(MESSAGES_BUILD, **values)
    fbs_template = (POSITION_RAW_FBS if raw else
                    POSITION_FBS if kind == "position" else FBS)
    files = {f"{name}_message.fbs": fill(fbs_template, **values)}
    if lang == "cpp":
        hdr_includes = [f"{name}/{name}_message_generated.h",
                        "talOS/devices/devices.h", "talOS/node/node.h"]
        impl_includes = [f"{name}/topics.h"]
        test_includes = ["rules_cc/cc/runfiles/runfiles.h",
                         f"{name}/{name}.h", f"{name}/topics.h",
                         "talOS/devices/devices.h",
                         "talOS/devices/testing.h",
                         "talOS/node/allocation_probe.h",
                         "talOS/node/testing.h"]
        neighbor = values["NEIGHBOR"]
        data = ["testdata/robot.toml", f"testdata/{name}.toml",
                f"testdata/{neighbor}.toml"]
        lib_deps = [":messages", f"{talos}//talOS/devices",
                    f"{talos}//talOS/node"]
        if kind == "position" and not raw:
            lib_deps.append(f"{talos}//talOS/mechanisms")
        build = fill(CC_BUILD, MESSAGES=messages,
                     DATA=bazel_list(data),
                     LIB_DEPS=bazel_list(lib_deps),
                     TEST_DEPS=bazel_list(cc_test_deps(name, talos)),
                     **values)
        hdr_template = CC_POSITION_HEADER if kind == "position" else CC_HEADER
        impl_template = CC_POSITION_IMPL if kind == "position" else CC_IMPL
        cc_test = fill(CC_TEST, INCLUDES=includes(test_includes), **values)
        testdata_subsystem = CC_TESTDATA_SUBSYSTEM
        if kind == "position":
            # The motor is named after the subsystem; the fixture starts it
            # on its home switch.
            cc_test = edited(cc_test, [
                (f'"{name}_motor"', f'"{name}"'),
                ("Mode::kVelocity", "Mode::kMotionMagic"),
                ("velocity_rps()", "position_rot()"),
                ("  SimHardware hw{sim};\n};\n",
                 fill(CC_POSITION_FIXTURE, **values)),
                # Moving off a switch that still reads closed is a fault.
                ("  Teleop();\n  Hold(30.0, 60ms);\n",
                 "  Teleop();\n"
                 "  SetHome(false);  // zeroed on the switch, it leaves it\n"
                 "  Hold(30.0, 60ms);\n"),
            ])
        if kind == "position" and raw:
            # The node's own homing and limits on its Motor and home switch:
            # no talOS/mechanisms, no parameter table.
            hdr_template = CC_POSITION_RAW_HEADER
            impl_template = CC_POSITION_RAW_IMPL
            pascal_name = values["PASCAL"]
            cc_test = edited(cc_test, [
                # A motor at rest on its home switch zeroes on its first tick.
                ("    sim.step(10ms);  // the mode is current before any lane "
                 "arrives\n",
                 "    // The mode is current before any lane arrives, and a "
                 "motor at rest on\n"
                 "    // its home switch has zeroed.\n"
                 "    sim.step(60ms);\n"),
                # Goals inside the node's travel, kMaxRot.
                ("  Hold(30.0, 60ms);\n\n", "  Hold(1.5, 60ms);\n\n"),
                ("  EXPECT_DOUBLE_EQ(request.demand, 30.0);\n",
                 "  EXPECT_DOUBLE_EQ(request.demand, 1.5);\n"),
                ("  EXPECT_DOUBLE_EQ(state.position_rot(), 30.0);\n",
                 "  EXPECT_DOUBLE_EQ(state.position_rot(), 1.5);\n"),
                (f"TEST_F({pascal_name}Test, OtherModesLaneIsIgnored) {{\n"
                 "  Teleop();\n",
                 f"TEST_F({pascal_name}Test, OtherModesLaneIsIgnored) {{\n"
                 "  Teleop();\n"
                 "  // Until the switch opens, no farther than "
                 "kHomeMarginRot.\n"
                 "  SetHome(false);\n"),
                ('  Hold(20.0, 40ms, "auto");\n',
                 '  Hold(1.0, 40ms, "auto");\n'),
                ("  EXPECT_DOUBLE_EQ(request.demand, 20.0);\n",
                 "  EXPECT_DOUBLE_EQ(request.demand, 1.0);\n"),
                (NAMESPACE_END.format(name=name),
                 fill(CC_POSITION_RAW_TESTS, **values)
                 + NAMESPACE_END.format(name=name)),
            ])
            testdata_subsystem = CC_POSITION_RAW_TESTDATA_SUBSYSTEM
        elif kind == "position":
            # A thin node over talos::mechanisms::PositionMechanism, whose
            # name is both its motor and its parameter table.
            hdr_includes.append("talOS/mechanisms/position_mechanism.h")
            cc_test = edited(cc_test, [
                # A motor on its home switch zeroes after home_samples ticks.
                ("    sim.step(10ms);  // the mode is current before any lane "
                 "arrives\n",
                 "    // The mode is current before any lane arrives, and a "
                 "motor on its home\n"
                 "    // switch has zeroed (home_samples ticks).\n"
                 "    sim.step(60ms);\n"),
                (f"// matrix: n/a 9 (the {name} reads no parameters)\n"
                 "// Once this node calls node.param(...), replace the line "
                 "above with a\n"
                 "// BadParameterFailsConstruction test.\n",
                 fill(CC_POSITION_PARAMETERS, **values)),
                (NAMESPACE_END.format(name=name),
                 fill(CC_POSITION_TESTS, **values)
                 + NAMESPACE_END.format(name=name)),
            ])
            testdata_subsystem = CC_POSITION_TESTDATA_SUBSYSTEM
        files.update({
            "BUILD": build,
            f"{name}.h": fill(hdr_template, INCLUDES=includes(hdr_includes),
                              **values),
            f"{name}.cc": fill(impl_template, INCLUDES=includes(impl_includes),
                               **values),
            f"{name}_main.cc": fill(CC_MAIN, **values),
            "node_test.cc": cc_test,
            "testdata/robot.toml": fill(CC_TESTDATA_ROBOT, **values),
            f"testdata/{name}.toml": fill(testdata_subsystem, **values),
            f"testdata/{neighbor}.toml": fill(CC_TESTDATA_NEIGHBOR, **values),
        })
    else:
        data = [f"{name}.py", "testdata/robot.toml"]
        pascal_name = pascal(name)
        imports = {
            name: "topics",
            f"{name}.{pascal_name}State": f"{pascal_name}State",
            f"{name}.{pascal_name}Target": f"{pascal_name}Target",
            "talos.testing": "Sim, SimHardware",
        }
        if kind == "position":
            imports[f"{name}.{pascal_name}Homing"] = f"{pascal_name}Homing"
        py_test_deps = [":messages_py", f"{talos}//talOS/python:testing"]
        if kind == "position" and not raw:
            py_node_deps = bazel_list(
                [":messages_py", f"{talos}//talOS/python:mechanisms"])
            py_test_deps.append(f"{talos}//talOS/python:mechanisms")
        else:
            py_node_deps = '[":messages_py"]'
        build = fill(PY_BUILD, MESSAGES=messages,
                     DATA=bazel_list(data),
                     NODE_DEPS=py_node_deps,
                     TEST_DEPS=bazel_list(py_test_deps), **values)
        node = fill(PY_NODE, **values)
        py_test = fill(PY_TEST, FROM_IMPORTS=import_lines(imports), **values)
        testdata_robot = PY_TESTDATA_ROBOT
        node_imports = {
            name: "topics",
            f"{name}.{pascal_name}Homing": f"{pascal_name}Homing",
            f"{name}.{pascal_name}State": f"{pascal_name}State",
            f"{name}.{pascal_name}Target": f"{pascal_name}Target",
        }
        if kind == "position":
            # The motor is named after the subsystem; setUp starts it at
            # rest on its home switch.
            py_test = edited(py_test, [
                (f'"{name}_motor"', f'"{name}"'),
                ("velocity_rps=demand", "position_rot=demand"),
                ("talos.Mode.VELOCITY", "talos.Mode.MOTION_MAGIC"),
                ("state.velocity_rps, 12.5", "state.position_rot, 0.0"),
                ("math.isfinite(state.velocity_rps)",
                 "math.isfinite(state.position_rot)"),
                ('0.0, 12.5)\n',
                 '0.0, 0.0)\n'
                 '        # Starts at rest on its home switch (closed reads\n'
                 '        # False, see set_home): zeroed without moving.\n'
                 f'        self.hw.set_digital_input("{name}", '
                 f'"{name}_home", False)\n'),
            ])
        if kind == "position" and raw:
            # The node's own homing and limits on its Motor and home switch:
            # no talos.mechanisms, no parameter table.
            node = fill(PY_POSITION_RAW_NODE,
                        FROM_IMPORTS=import_lines(node_imports), **values)
            py_test = edited(py_test, [
                # A motor at rest on its home switch zeroes on its first
                # tick.
                ("        self.sim.step(0.01)\n",
                 "        self.sim.step(0.06)  # at rest on a switch: zeroed\n"),
                # Goals inside the node's travel, MAX_ROT, off the switch.
                ("        self.teleop()\n        self.hold(30.0, 0.06)\n",
                 "        self.teleop()\n"
                 "        self.set_home(False)  # zeroed on the switch, it "
                 "leaves it\n"
                 "        self.hold(1.5, 0.06)\n"),
                ("        self.assertEqual(request.demand, 30.0)\n",
                 "        self.assertEqual(request.demand, 1.5)\n"),
                ('        self.teleop()\n'
                 '        self.hold(30.0, 0.04, source="auto")',
                 '        self.teleop()\n'
                 '        self.set_home(False)  # until it opens, no farther '
                 'than HOME_MARGIN_ROT\n'
                 '        self.hold(30.0, 0.04, source="auto")'),
                ('        self.hold(20.0, 0.04, source="auto")\n',
                 '        self.hold(1.0, 0.04, source="auto")\n'),
                ("        self.assertEqual(request.demand, 20.0)\n",
                 "        self.assertEqual(request.demand, 1.0)\n"),
                ("\n\nif __name__",
                 fill(PY_POSITION_RAW_TESTS, **values)
                 + "\n\nif __name__"),
            ])
            testdata_robot = PY_POSITION_RAW_TESTDATA_ROBOT
        elif kind == "position":
            # A thin node over talos.mechanisms.PositionMechanism, whose name
            # is both its motor and its parameter table.
            node_imports["talos.mechanisms"] = "PositionMechanism, PositionPhase"
            node = fill(PY_POSITION_NODE,
                        FROM_IMPORTS=import_lines(node_imports), **values)
            py_test = edited(py_test, [
                (f"    # matrix: n/a 9 (the {name} reads no parameters)\n"
                 "    # Once this node calls node.param(...), replace the "
                 "line above with a\n"
                 "    # test_bad_parameter_fails_construction test.\n",
                 fill(PY_POSITION_PARAMETERS, **values)),
                # A motor on its home switch zeroes after home_samples ticks.
                ("        self.sim.step(0.01)\n",
                 "        self.sim.step(0.06)  # home_samples ticks on a switch\n"),
                ("\n\nif __name__",
                 fill(PY_POSITION_TESTS, **values) + "\n\nif __name__"),
            ])
            testdata_robot = PY_POSITION_TESTDATA_ROBOT
        files.update({
            "BUILD": build,
            f"{name}.py": node,
            "node_test.py": py_test,
            "testdata/robot.toml": fill(testdata_robot, **values),
        })
    return files
