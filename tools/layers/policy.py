"""Layer definitions, policy tables, shared dataclasses, and package mapping.

Holds the ARCHITECTURE.md layer tables (REQ-CONTRACT-15, REQ-CONTRACT-16),
AGENTS.md forbidden headers/symbols/targets (REQ-SAFE-27, REQ-SAFE-42),
shared `Set`/`Check`/`SourceViolation` dataclasses, file/path/symlink helpers,
git tracked-file discovery, and `run_layer_mapping_checks`.
"""

import dataclasses
import fnmatch
import os
import posixpath
import re
import sys

from .. import git_workspace as _git_workspace


# ARCHITECTURE.md "Layers", bottom up. Each entry is (layer, packages).
STACK = (
    ("rtms", ("talOS/memory", "talOS/ipc", "talOS/rtms")),
    ("events", ("talOS/events",)),
    ("node", ("talOS/node",)),
    ("devices", ("talOS/devices",)),
)

# talOS packages built on the stack: processes and framework nodes, the C ABI
# and the Python API over it. No stack layer depends on them.
ON_THE_STACK = (
    "talOS/bridge",
    "talOS/launcher",
    "talOS/mechanisms",
    "talOS/node_api",
    "talOS/python",
    "talOS/rtms_udp",
    "talOS/simulation",
    "talOS/systemcore",
    "talOS/telemetry",
    "talOS/teleop",
)

# "talOS/node drives no hardware": layers below node never depend on
# talOS/hardware; talOS/node reads only //talOS/hardware:config (timeouts and
# actuator ownership for loop tier) through talOS/configuration
# (ARCHITECTURE.md "Allowed dependencies").
HARDWARE = "talOS/hardware"
HARDWARE_CONFIG = "talOS/hardware:config"

# Reusable / shared talOS packages beside the stack (ARCHITECTURE.md).
BESIDE_THE_STACK = (
    "talOS/build",
    "talOS/configuration",
    "talOS/driver_station",
    "talOS/dynamics",
    "talOS/geometry",
    "talOS/introspection",
    "talOS/msgs",
    "talOS/process",
    "talOS/protocol",
    "talOS/schema",
    "talOS/units",
)

# Robot code, reusable FRC libraries/nodes, and what sits beside talOS; talOS
# never depends on them. An in-tree robot (robot_roots) joins it, NODE_ROOTS
# and CC_NODE_DEP_ROOTS without being listed. tools/scaffold_testdata holds
# new_subsystem's goldens, scaffolded robot nodes built by `bazel build //...`.
OUTSIDE_TALOS = ("bench", "examples", "frc", "studio",
                 "tools/scaffold_testdata")
# What makes a top-level directory an in-tree robot: the layout
# `new_robot` writes (bench/ has it too).
ROBOT_CONFIG = "main_processor/configuration/robot.toml"

# Exhaustive package/root registries so newly added talOS/<pkg> packages or
# top-level robot roots fail closed until explicitly mapped to a layer.
KNOWN_TALOS_PACKAGES = (
    frozenset(p for _, pkgs in STACK for p in pkgs) |
    frozenset(ON_THE_STACK) |
    frozenset({HARDWARE}) |
    frozenset(BESIDE_THE_STACK)
)
KNOWN_TOP_LEVEL_BUILD_ROOTS = (
    frozenset(r for r in OUTSIDE_TALOS if "/" not in r) |
    frozenset({"talOS", "third_party", "tools"})
)

# Where robot, FRC, example and bench node packages live, and the scaffold
# goldens, which are robot nodes as new_subsystem writes them.
NODE_ROOTS = ("bench", "examples", "frc", "tools/scaffold_testdata")
NODE_GENERATORS = ("talos_cc_node", "talos_py_node", "talos_cc_shared_node")

# Where non-testonly C++ nodes and node libraries outside talOS/ live for the
# Layer isolation direct-dependency check (AGENTS.md).
CC_NODE_DEP_ROOTS = ("bench", "examples", "frc", "tools/scaffold_testdata")
CC_NODE_GENERATORS = ("talos_cc_node", "talos_cc_shared_node")

# Rule kinds under talOS/simulation/mujoco/... whose linkage and visibility are
# confined to talOS/simulation/mujoco/... (prevents cc_library, cc_import, and
# alias wrappers from leaking @mujoco outside the package).
MUJOCO_CONFINED_KINDS = (
    "cc_library",
    "cc_shared_library",
    "cc_import",
    "alias",
)

# Public MuJoCo gateway plugin targets: visible to external robot
# repositories so they can define GameRules and build custom gateways with
# talos_mujoco_gateway (//talOS/build:mujoco.bzl), while still forbidden as
# dependencies of C++ nodes (FORBIDDEN_NODE_DEPS) and of packages outside
# talOS/simulation/mujoco/... within this repository (outside-mujoco).
# :plant_testing and :stepped_sim (talos_mujoco_stepped_sim) are testonly so
# only external tests and simulators can link them, and
# run_public_library_deps_checks enforces that none of the non-testonly
# targets leak confined MuJoCo or framework internals through `deps`.
MUJOCO_PUBLIC_PLUGIN_TARGETS = frozenset({
    "talOS/simulation/mujoco:world_rules",
    "talOS/simulation/mujoco:game",
    "talOS/simulation/mujoco:frc_match_rules",
    "talOS/simulation/mujoco:no_game_rules",
    "talOS/simulation/mujoco:gateway_runner",
    "talOS/simulation/mujoco:plant_testing",
    "talOS/simulation/mujoco:model_audit",
    "talOS/simulation/mujoco:stepped_sim",
})
MUJOCO_PLUGIN_NON_TESTONLY_TARGETS = tuple(sorted(
    t for t in MUJOCO_PUBLIC_PLUGIN_TARGETS
    if t not in (
        "talOS/simulation/mujoco:plant_testing",
        "talOS/simulation/mujoco:model_audit",
        "talOS/simulation/mujoco:stepped_sim",
    )
))

# Privileged framework libraries outside the stack's transport layers: no
# node depends on one directly, and none is visible to a node package. Both
# FORBIDDEN_NODE_DEPS and RESTRICTED_INTERNAL_TARGETS list them.
_PRIVILEGED_FRAMEWORK_LIBRARIES = (
    "talOS/events:events",
    "talOS/events:events_os",
    "talOS/events:input_replay",
    "talOS/hardware:endpoint",
    "talOS/hardware:sim_backend",
    "talOS/hardware:sim_physics",
    "talOS/telemetry:telemetry",
    "talOS/telemetry:channels",
    "talOS/teleop:teleop",
    "talOS/node_api:node_api",
    "talOS/bridge:node_lib",
    "talOS/systemcore:node_lib",
    "talOS/systemcore:hal_backend",
    "talOS/rtms_udp:node",
    "talOS/rtms_udp:relay",
    "talOS/rtms_udp:udp_link",
    "talOS/introspection:registry",
    "talOS/introspection:reporter",
    "talOS/introspection:lock_file",
    "talOS/launcher:launcher_lib",
    "talOS/simulation:schedules",
    "talOS/simulation:gateway_main",
    "talOS/simulation/mujoco:gateway_extension",
    "talOS/simulation/mujoco:plant",
    "talOS/simulation/mujoco:scripted_shooter",
    "talOS/simulation/mujoco/arena:rules",
)
FORBIDDEN_NODE_DEPS = (
    "talOS/rtms/...",
    "talOS/ipc/...",
    "talOS/memory/...",
    "talOS/hardware:codecs",
    "talOS/hardware:hardware",
    "talOS/node:*",
    "talOS/devices:access",
    "talOS/devices:access_hdr",
    "talOS/simulation/mujoco/...",
    *_PRIVILEGED_FRAMEWORK_LIBRARIES,
)
FORBIDDEN_NODE_DEPS_EXCLUDE = ("talOS/node:node",)

# Targets that must never be //visibility:public and must not be visible to
# robot/example/bench node packages (structural layer isolation enforcement).
RESTRICTED_INTERNAL_TARGETS = (
    "talOS/node:access",
    "talOS/node:access_hdr",
    "talOS/node:loop_port",
    "talOS/devices:access",
    "talOS/devices:access_hdr",
    "talOS/rtms:rtms",
    "talOS/rtms:wake",
    "talOS/rtms:process_liveness",
    "talOS/memory:shared_memory",
    "talOS/memory:residency",
    "talOS/memory:lock_file",
    *_PRIVILEGED_FRAMEWORK_LIBRARIES,
)
# Hardware wire and raw IPC targets: never //visibility:public, and not visible
# to any node package except WIRE_CLI_PACKAGES (which host standalone dev CLIs).
RESTRICTED_WIRE_TARGETS = (
    "talOS/hardware:codecs",
    "talOS/hardware:hardware",
    "talOS/ipc:ipc",
)
WIRE_CLI_PACKAGES = frozenset({
    "bench/main_processor/swerve_module",
})
# The libraries every robot node links. Their privileged dependencies live
# in `implementation_deps`, whose headers do not reach the nodes' compiles
# (ARCHITECTURE.md "Allowed dependencies"). run_public_library_deps_checks
# fails closed unless its walk starts from both.
PUBLIC_FRAMEWORK_LIBRARIES = ("talOS/node:node", "talOS/devices:devices")

# What talOS/python may depend on directly outside itself.
PYTHON_GATEWAYS = ("talOS/node_api", "talOS/schema", "talOS/build",
                   "talOS/msgs")

# REQ-SAFE-35: studio/review is an offline log viewer and must never depend
# directly on talOS/rtms, talOS/ipc, talOS/protocol or talOS/bridge, nor
# transitively on RTMS segment/wake, IPC, UDP protocol, hardware UDP endpoint,
# shared_memory, bridge runtime or node/devices. Pure wire codecs
# (talOS/protocol:frame, talOS/hardware:codecs) stay allowed.
REVIEW_FORBIDDEN_DIRECT_DEPS = (
    "talOS/rtms/...",
    "talOS/ipc/...",
    "talOS/protocol/...",
    "talOS/bridge/...",
    "talOS/systemcore/...",
)
REVIEW_FORBIDDEN_TRANSITIVE_DEPS = (
    "talOS/rtms:rtms",
    "talOS/rtms:wake",
    "talOS/ipc/...",
    "talOS/protocol:protocol",
    "talOS/hardware:endpoint",
    "talOS/hardware:hardware",
    "talOS/hardware:sim_backend",
    "talOS/hardware:sim_physics",
    "talOS/memory:shared_memory",
    "talOS/bridge:node_lib",
    "talOS/bridge:hardware_node",
    "talOS/systemcore:node_lib",
    "talOS/systemcore:hardware_node",
    "talOS/systemcore:systemcore_node",
    "talOS/node/...",
    "talOS/devices/...",
)

# Generated targets another package may depend on: messages, and C++ nodes
# exported for talos.cpp_node (ARCHITECTURE.md "Allowed dependencies").
SHARED_GENERATORS = ("talos_messages", "talos_cc_shared_node")

# (from, to) -> reason. Must remain empty; any stale entry fails the check.
ALLOWLIST = {}

# C++ source bypass scan (AGENTS.md, REQ-SAFE-27).
# Every tracked C++ file under SCANNED_SOURCE_ROOTS is scanned (regardless of
# what macros its BUILD uses), as is any file outside EXCLUDED_SOURCE_PREFIXES
# (e.g. a standalone robot repository at the workspace root or a `<robot>/` dir).
SCANNED_SOURCE_ROOTS = (
    "bench/",
    "examples/",
    "frc/",
    "tools/scaffold_testdata/",
)
EXCLUDED_SOURCE_PREFIXES = (
    "talOS/",
    "third_party/",
    "studio/",
    "tools/",
)
STARLARK_BASENAMES = frozenset({"BUILD", "BUILD.bazel"})
STARLARK_SUFFIXES = frozenset({".bzl"})

# Explicit non-C++ files skipped from the C++ source scan (fail closed: any
# suffix or extensionless filename not listed here — including .txt, .mm,
# .tlh, .tli, and arbitrary extensionless headers — IS scanned as C++).
# Files referenced via BUILD `hdrs` or `textual_hdrs` are scanned as C++
# even if their suffix appears here.
NON_CPP_BASENAMES = frozenset({
    "BUILD",
    "BUILD.bazel",
    "MODULE.bazel",
    "REPO.bazel",
    "WORKSPACE",
    "WORKSPACE.bazel",
    "README",
    "LICENSE",
    "COPYING",
    "AUTHORS",
    "NOTICE",
    ".gitignore",
    ".gitattributes",
    ".bazelrc",
    ".bazelignore",
    ".bazelversion",
    ".clang-format",
    ".clang-tidy",
    ".editorconfig",
})
NON_CPP_SUFFIXES = frozenset({
    ".md",
    ".py",
    ".pyi",
    ".toml",
    ".fbs",
    ".json",
    ".yaml",
    ".yml",
    ".sh",
    ".bzl",
    ".bazel",
    ".bazelrc",
    ".lock",
    ".png",
    ".svg",
    ".jpg",
    ".jpeg",
    ".gif",
    ".webp",
    ".ico",
    ".pdf",
    ".tlog",
    ".mp4",
    ".webm",
    ".glb",
})
NON_CPP_BASENAMES_LOWER = frozenset(b.lower() for b in NON_CPP_BASENAMES)
# Refused as `#include` targets even though `.txt` files under scanned roots
# are still scanned as C++ (prevents smuggling via cross-package/generated
# non-C++ files that discovery skips or does not reach).
FORBIDDEN_INCLUDE_SUFFIXES = NON_CPP_SUFFIXES | frozenset({".txt"})


FORBIDDEN_INCLUDE_EXACT = frozenset({
    "talOS/node/access.h",
    "talOS/node/internal.h",
    "talOS/devices/access.h",
    "talOS/hardware/config_error.h",
    "talOS/hardware/config_wire.h",
    "talOS/hardware/endpoint.h",
    "talOS/hardware/feedback.h",
    "talOS/hardware/gate.h",
    "talOS/hardware/gateway.h",
    "talOS/hardware/gateway_health.h",
    "talOS/hardware/messages.h",
    "talOS/hardware/packet.h",
    "talOS/hardware/sim_backend.h",
    "talOS/hardware/sim_models.h",
    "talOS/hardware/sim_noise.h",
    "talOS/hardware/sim_physics.h",
    "talOS/hardware/sim_plant.h",
    "talOS/hardware/sim_world_state.h",
    "talOS/events/event_loop_base.h",
    "talOS/events/handles.h",
    "talOS/events/input_replay.h",
    "talOS/events/realtime_event_loop.h",
    "talOS/events/replay_event_loop.h",
    "talOS/events/simulated_event_loop.h",
    "talOS/events/wake_channel_wait.h",
    "talOS/simulation/schedules.h",
    "talOS/simulation/gateway_main.h",
    "talOS/telemetry/channels.h",
    "talOS/telemetry/node.h",
    "talOS/teleop/node.h",
    "talOS/bridge/node.h",
    "talOS/introspection/registry.h",
    "talOS/introspection/reporter.h",
})
FORBIDDEN_INCLUDE_PREFIXES = (
    "talOS/rtms/",
    "talOS/ipc/",
    "talOS/memory/",
    "talOS/hardware/request",
    "talOS/events/os/",
    "talOS/node_api/",
)
MUJOCO_INCLUDE_PREFIX_LOWER = "talos/simulation/mujoco/"
MUJOCO_TARGET_PREFIX_LOWER = "talos/simulation/mujoco:"
MUJOCO_PUBLIC_PLUGIN_TARGETS_LOWER = frozenset(
    t.lower() for t in MUJOCO_PUBLIC_PLUGIN_TARGETS)
MUJOCO_STARLARK_GATEWAY_BINARIES_LOWER = frozenset({
    "talos/simulation/mujoco:sim_gateway",
    "talos/simulation/mujoco/arena:sim_gateway",
})
MUJOCO_PLUGIN_CPP_HEADERS_LOWER = frozenset({
    "talos/simulation/mujoco/frc_match_rules.h",
    "talos/simulation/mujoco/game.h",
    "talos/simulation/mujoco/stepped_sim.h",
    "talos/simulation/mujoco/world_rules.h",
})
MUJOCO_PLUGIN_TEST_CPP_HEADERS_LOWER = (
    MUJOCO_PLUGIN_CPP_HEADERS_LOWER | frozenset({
        "talos/simulation/mujoco/plant.h",
        "talos/simulation/mujoco/model_audit.h",
    }))
NEVER_EXEMPT_INCLUDES = frozenset({
    "talOS/node/access.h",
    "talOS/node/internal.h",
    "talOS/devices/access.h",
})
FORBIDDEN_INCLUDE_EXACT_LOWER = frozenset(
    h.lower() for h in FORBIDDEN_INCLUDE_EXACT)
FORBIDDEN_INCLUDE_PREFIXES_LOWER = tuple(
    p.lower() for p in FORBIDDEN_INCLUDE_PREFIXES)
NEVER_EXEMPT_INCLUDES_LOWER = frozenset(
    h.lower() for h in NEVER_EXEMPT_INCLUDES)
FORBIDDEN_SYMBOLS = (
    ("NodeAccess", re.compile(r"\bNodeAccess\b")),
    ("add_hardware_request", re.compile(r"\badd_hardware_request\b")),
    ("add_target_lane_publisher", re.compile(r"\badd_target_lane_publisher\b")),
    ("add_internal_driver_station_subscription",
     re.compile(r"\badd_internal_driver_station_subscription\b")),
    ("mark_driver_station_reader",
     re.compile(r"\bmark_driver_station_reader\b")),
    ("HardwareAccess", re.compile(r"\bHardwareAccess\b")),
    ("note_live_target", re.compile(r"\bnote_live_target\b")),
)
# Safety & commissioning symbols enforced on non-test, non-CLI robot C++
# sources (tests/fixtures may call AllowUntargetedOutputs and inspect
# TargetEnvelope; NON_NODE_CLI_FILES entries such as send_target.cc may
# assemble TargetEnvelope directly).
ROBOT_SAFETY_CPP_SYMBOLS = (
    ("AllowUntargetedOutputs",
     re.compile(r"\bAllowUntargetedOutputs\b"),
     "forbidden-untargeted-outputs",
     "references `AllowUntargetedOutputs` (robot nodes must gate outputs on a "
     "live `talos::Target` instead of calling `AllowUntargetedOutputs`)",
     "AGENTS.md / REQ-SAFE-42"),
    ("TargetEnvelope",
     re.compile(r"\bTargetEnvelope\b"),
     "forbidden-target-envelope",
     "references `TargetEnvelope` (target lanes must be read through "
     "`talos::Target` and written through `talos::TargetLane`, never raw "
     "`TargetEnvelope`)",
     "AGENTS.md#hard-boundaries"),
)

# Standalone non-node CLI binaries sitting beside a node package (not linked
# by any talos_cc_node or node library). Each entry names the exact normalized
# transport/wire headers that CLI may include; every header is checked
# individually for staleness so the allowlist only shrinks header by header.
# NodeAccess, HardwareAccess, node/access.h, node/internal.h, devices/access.h,
# add_hardware_request, note_live_target, token pasting, trigraphs, non-C++
# includes, computed includes and syntax errors are never exempted.
NON_NODE_CLI_FILES = {
    "bench/main_processor/swerve_module/send_target.cc": frozenset({
        "talOS/hardware/packet.h",
        "talOS/ipc/publisher.h",
        "talOS/ipc/subscriber.h",
    }),
}

# Standalone non-node CLI binaries in talOS (such as bringup monitors)
# permitted to observe raw `TargetEnvelope` when `--cli-allowlist` is not
# given; verified statically against BUILD ASTs by `verify_cli_envelope_files`
# (never allows `AllowUntargetedOutputs` or forbidden headers).
DEFAULT_CLI_ENVELOPE_FILES = frozenset({
    "frc/drivetrain/monitor.cc",
})

# Narrow in-repo parity test exemption: `frc/simulation/swerve_dynamics_parity_test.cc`
# is a `cc_test` (linking testonly `//talOS/hardware:sim_physics_testing`) that
# checks 1:1 parity between `frc::trajectory::SwerveDynamicModel` and
# `talos::hardware::sim::PhysicsSimBackend`. Checked header-by-header for
# staleness; never applies to non-test files, `NEVER_EXEMPT_INCLUDES`, or
# standalone robot repositories.
SIM_PARITY_TEST_INCLUDES = {
    "frc/simulation/swerve_dynamics_parity_test.cc": frozenset({
        "talOS/hardware/messages.h",
        "talOS/hardware/sim_physics.h",
    }),
}


ROBOT_SAFETY_PYTHON_NAMES = {
    "allow_untargeted_outputs": (
        "uses `allow_untargeted_outputs` (robot nodes must gate outputs on a "
        "live `talos.Target` instead of calling `allow_untargeted_outputs`)",
        "AGENTS.md / REQ-SAFE-42",
    ),
    "TargetEnvelope": (
        "uses `TargetEnvelope` (target lanes must be read through "
        "`talos.Target` and written through `talos.TargetLane`, never raw "
        "`TargetEnvelope`)",
        "AGENTS.md#hard-boundaries",
    ),
    "_target_envelope": (
        "uses `_target_envelope` (target lanes must be read through "
        "`talos.Target` and written through `talos.TargetLane`, never raw "
        "target envelopes)",
        "AGENTS.md#hard-boundaries",
    ),
}
ROBOT_SAFETY_FORMAT_FIELD_RE = re.compile(
    r"\{[^{}!:]*\.(?:allow_untargeted_outputs|TargetEnvelope|"
    r"_target_envelope)\b"
)


@dataclasses.dataclass(frozen=True)
class Set:
    """A set of targets: the include patterns minus the exclude patterns.

    A pattern is `pkg/...` (the package and every package below it), `pkg:*`
    (one package) or `pkg:target` (one target). `rules_only` keeps rule
    targets only (no source or generated files); `only_kinds` and
    `only_generators` narrow to rules matching any named rule kind or
    generator macro; `except_generators` drops the targets a named macro
    generated; `except_testonly` drops testonly targets (every test rule).
    """
    include: tuple
    exclude: tuple = ()
    rules_only: bool = False
    except_generators: tuple = ()
    except_testonly: bool = False
    only_kinds: tuple = ()
    only_generators: tuple = ()


@dataclasses.dataclass(frozen=True)
class Check:
    """`frm` must not reach any of `to` (kind "path": through any number of
    dependencies; kind "direct": in one). `source` narrows `frm`'s set."""
    name: str
    frm: str
    to: tuple
    kind: str = "path"
    exclude: tuple = ()
    rules_only: bool = False
    except_generators: tuple = ()
    source: Set = None
    only_kinds: tuple = ()

    def target_set(self, to):
        return Set(tuple(to), self.exclude, self.rules_only,
                   self.except_generators, only_kinds=self.only_kinds)

    def search(self, backend, to):
        """The path or direct dependencies from `frm` to `to`, or []."""
        source = self.source or Set((self.frm,))
        target = self.target_set(to)
        if self.kind == "path":
            return backend.somepath(source, target)
        return backend.direct(source, target)


@dataclasses.dataclass(frozen=True)
class SourceViolation:
    path: str
    line: int
    kind: str
    detail: str
    header: str = ""
    rule: str = ""


def robot_roots(files):
    """The top-level directories among tracked `files` that hold an in-tree
    robot (ROBOT_CONFIG), sorted."""
    return tuple(sorted({
        path.split("/", 1)[0] for path in files
        if path.count("/") == ROBOT_CONFIG.count("/") + 1
        and path.split("/", 1)[1] == ROBOT_CONFIG
        and path.split("/", 1)[0] != "talOS"}))


def recursive(package):
    return package + "/..."


def _normalize_include(header):
    """Canonicalizes an included header path for bypass matching."""
    norm = posixpath.normpath(header.replace("\\", "/"))
    while norm.startswith("../"):
        norm = norm[3:]
    if norm.startswith("./"):
        norm = norm[2:]
    marker = "/talos/"
    lower = norm.lower()
    if marker in lower:
        norm = norm[lower.rindex(marker) + 1:]
    return norm


def _is_forbidden_include(norm, *, starlark=False, mujoco_plugin=False,
                          is_test_cpp=False):
    lower = norm.lower()
    if lower in FORBIDDEN_INCLUDE_EXACT_LOWER:
        return True
    if lower.startswith(FORBIDDEN_INCLUDE_PREFIXES_LOWER):
        return True
    if (lower == "talos/simulation/mujoco" or
            lower.startswith(MUJOCO_INCLUDE_PREFIX_LOWER) or
            lower.startswith(MUJOCO_TARGET_PREFIX_LOWER)):
        # C++ code outside talOS/ may never include anything under
        # talOS/simulation/mujoco/, except inside a verified standalone
        # MuJoCo gateway plugin package (game.h, world_rules.h,
        # stepped_sim.h, and in
        # *_test.cc / *_test.h only plant.h). Starlark data/env labels to
        # MJCF `.xml` models and the gateway binaries stay allowed; verified
        # standalone plugin BUILD files may also reference
        # MUJOCO_PUBLIC_PLUGIN_TARGETS.
        if starlark:
            if (lower.endswith(".xml") or
                    lower in MUJOCO_STARLARK_GATEWAY_BINARIES_LOWER):
                return False
            if (mujoco_plugin and
                    lower in MUJOCO_PUBLIC_PLUGIN_TARGETS_LOWER):
                return False
            return True
        if mujoco_plugin:
            allowed = (MUJOCO_PLUGIN_TEST_CPP_HEADERS_LOWER if is_test_cpp
                       else MUJOCO_PLUGIN_CPP_HEADERS_LOWER)
            if lower in allowed:
                return False
        return True
    return False


def _is_plugin_test_cpp(path):
    """True for `*_test.cc` and `*_test.h` test files."""
    base = posixpath.basename(path).lower()
    return base.endswith(("_test.cc", "_test.h"))


def _is_test_or_fixture_path(path):
    """True for test files (`_test.cc`, `_test.h`, `_test.py`, `test_*.py`),
    test-support files (`*_test_support.*`), and `/testdata/` fixtures."""
    norm_lower = path.replace("\\", "/").lower()
    if "/testdata/" in norm_lower or norm_lower.startswith("testdata/"):
        return True
    base = posixpath.basename(norm_lower)
    if base.endswith(("_test.cc", "_test.h", "_test.py")):
        return True
    if base.startswith("test_") and base.endswith(".py"):
        return True
    if (fnmatch.fnmatchcase(base, "*_test_support.*") and
            not base.endswith(".")):
        return True
    return False


def _is_non_cpp_include(norm):
    """True when an `#include` target has a non-C++ basename or suffix."""
    base = posixpath.basename(norm)
    if base.lower() in NON_CPP_BASENAMES_LOWER:
        return True
    return posixpath.splitext(base)[1].lower() in FORBIDDEN_INCLUDE_SUFFIXES


def _is_in_scanned_tree(path):
    """True when `path` is under bench/, examples/, tools/scaffold_testdata/,
    or another robot tree outside talOS/ and repo tooling."""
    if path.startswith(SCANNED_SOURCE_ROOTS):
        return True
    if path.startswith(EXCLUDED_SOURCE_PREFIXES):
        return False
    return True


def _is_starlark_file(path):
    base = os.path.basename(path)
    if base in STARLARK_BASENAMES:
        return True
    return os.path.splitext(base)[1].lower() in STARLARK_SUFFIXES


def _is_non_cpp_file(path):
    base = os.path.basename(path)
    if base in NON_CPP_BASENAMES:
        return True
    return os.path.splitext(base)[1].lower() in NON_CPP_SUFFIXES


def _owning_bazel_package(path, build_pkgs):
    """Nearest ancestor directory of `path` present in `build_pkgs`, or None."""
    cur = posixpath.dirname(path)
    while True:
        if cur in build_pkgs:
            return cur
        if not cur:
            return None
        cur = posixpath.dirname(cur)


def run_layer_mapping_checks(files, out=sys.stdout):
    """Fails closed if any tracked `BUILD` / `BUILD.bazel` file lives in an
    unmapped `talOS/<pkg>` package or an unmapped top-level root outside
    `OUTSIDE_TALOS` and the in-tree robots (robot_roots) (in a repository that
    owns `talOS/`)."""
    failures = 0
    has_talos_tree = any(path.startswith("talOS/") for path in files)
    known_roots = KNOWN_TOP_LEVEL_BUILD_ROOTS | frozenset(robot_roots(files))
    checked = 0
    for path in sorted(files):
        base = os.path.basename(path)
        if base not in STARLARK_BASENAMES:
            continue
        checked += 1
        parts = path.split("/")
        if len(parts) == 1:
            continue
        root = parts[0]
        if root == "talOS":
            if len(parts) == 2:
                failures += 1
                print(f"VIOLATION {path}: unmapped root talOS/ package is not "
                      f"assigned to a layer in tools/check_layers.py "
                      f"(AGENTS.md / REQ-CONTRACT-16)", file=out)
                continue
            talos_pkg = f"talOS/{parts[1]}"
            if talos_pkg not in KNOWN_TALOS_PACKAGES:
                failures += 1
                print(f"VIOLATION {path}: unmapped talOS package "
                      f"`{talos_pkg}` is not assigned to a layer in "
                      f"tools/check_layers.py (AGENTS.md / REQ-CONTRACT-16)",
                      file=out)
        elif has_talos_tree and root not in known_roots:
            failures += 1
            print(f"VIOLATION {path}: unmapped top-level Bazel root `{root}/` "
                  f"is not covered by OUTSIDE_TALOS in tools/check_layers.py "
                  f"and holds no {ROBOT_CONFIG} (AGENTS.md / "
                  f"REQ-CONTRACT-16)", file=out)
    if not failures:
        print(f"Layer package mapping check passed ({checked} BUILD file(s))",
              file=out)
    return failures


def _has_symlink_component(path, root=None):
    """True when `path` is a symlink or traverses a symlinked directory.

    For relative paths (such as every path from `git ls-files`), checks every
    path component from the workspace root down. When `root` is given, checks
    every component below `root`. For bare absolute paths without `root`,
    checks `os.path.islink(path)` (and `read_source_file` also opens with
    `O_NOFOLLOW`) so host OS symlinks such as macOS `/var -> /private/var` do
    not cause false positives."""
    if root is not None:
        rel = os.path.relpath(path, root)
        if rel == ".." or rel.startswith(".." + os.sep):
            return True
        cur = root
        for part in rel.split(os.sep):
            if not part or part == ".":
                continue
            cur = os.path.join(cur, part)
            if os.path.islink(cur):
                return True
        return False
    if not os.path.isabs(path):
        cur = ""
        for part in path.replace("\\", "/").split("/"):
            if not part or part == ".":
                continue
            cur = f"{cur}/{part}" if cur else part
            if os.path.islink(cur):
                return True
        return False
    return os.path.islink(path)


def tracked_files(root=None):
    """Returns tracked files from git (excluding gitlink submodule entries);
    fails closed on error or empty index."""
    return _git_workspace.tracked_files(
        root, exclude_submodules=True, fail_on_empty=True,
        error_cls=RuntimeError)


def read_source_file(path, root=None):
    full = os.path.join(root, path) if root is not None else path
    if _has_symlink_component(full, root=root):
        raise OSError(f"refusing symlink path: {path}")
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    fd = os.open(full, flags)
    with os.fdopen(fd, "r", encoding="utf-8-sig") as f:
        return f.read()
