"""Checks the Bazel dependency graph and robot node sources against
ARCHITECTURE.md's layers and RULES.md 1, 2, 7, and 8.

    python3 tools/check_layers.py                # from the workspace root
    python3 tools/check_layers.py --source-only  # C++ bypass scan only (no Bazel)
    python3 tools/check_layers.py --root DIR     # full Bazel + source checks on a standalone robot repo

The Bazel checks are `bazel query` expressions that must come back empty: a
`somepath` from a lower set of targets to a higher one, or the direct
dependencies of a set that must reach the rest of talOS through one gateway.
The table below is ARCHITECTURE.md "Layers" and "Allowed dependencies"
(REQ-CONTRACT-15, REQ-CONTRACT-16) and RULES.md 2 (REQ-SAFE-27):

- the stack: rtms (with memory and ipc) < events < node < devices; a layer
  never depends on a layer above it, nor on the talOS packages built on the
  stack (the bridge, launcher, simulator, framework nodes, node_api,
  python); layers below node never depend on talOS/hardware, and talOS/node
  depends only on //talOS/hardware:config (timeouts and actuator ownership
  via talOS/configuration), never on //talOS/hardware:hardware or any other
  target in talOS/hardware/...;
- nothing under talOS/ depends on a robot, an example, the bench, the
  scaffold goldens (tools/scaffold_testdata), a controller processor's
  program or studio/;
- talOS/dynamics is a zero-dependency leaf (depends on no other talOS/ package);
  talOS/geometry never depends on talOS/trajectory; non-testonly
  talOS/trajectory depends within talOS/ only on talOS/geometry and
  talOS/dynamics;
- only talOS/simulation/mujoco/... links C++ libraries under
  talOS/simulation/mujoco/... inside this repository, and only the five
  public MuJoCo gateway plugin targets (`MUJOCO_PUBLIC_PLUGIN_TARGETS`:
  `:world_rules`, `:game`, `:no_game_rules`, `:gateway_runner`, and testonly
  `:plant_testing`) may have visibility outside `talOS/simulation/mujoco/...`
  (for external robot repositories building custom gateways via
  `talos_mujoco_gateway`);
- every tracked `talOS/<pkg>` package and top-level Bazel root is explicitly
  mapped to a layer (unmapped packages/roots fail closed); an in-tree robot,
  a top-level directory holding `main_processor/configuration/robot.toml` as
  `new_robot` writes it, is robot code like bench/ without being listed;
- talOS/python reaches the rest of talOS only through talOS/node_api's C ABI,
  generated messages and schemas, and C++ nodes exported for talos.cpp_node;
- a robot, example, bench or scaffold golden node package depends directly
  on no rule of another node package but its talos_messages targets and the
  C++ nodes it exports for talos.cpp_node; this holds for every target of
  the package, its tests included, so a node's own targets never link
  another node's class;
- outside node packages (under the same roots), only a testonly target
  links a node package's rule other than those and its node binaries: a
  test of several nodes together may link their libraries, and nothing that
  ships can;
- non-testonly C++ nodes (`talos_cc_node`, `talos_cc_shared_node`) and
  `cc_library` targets outside `talOS/` never depend directly on
  `//talOS/rtms/...`, `//talOS/ipc/...`, `//talOS/memory/...`,
  `//talOS/hardware:hardware`, `//talOS/devices:{access,access_hdr}`,
  `//talOS/events:{events,events_os,input_replay}`,
  `//talOS/telemetry:{telemetry,channels}`, `//talOS/teleop:teleop`,
  `//talOS/node_api:node_api`, `//talOS/bridge:node_lib`,
  `//talOS/introspection:{registry,reporter}`, `//talOS/launcher:launcher_lib`,
  `//talOS/simulation/mujoco/...` (including `MUJOCO_PUBLIC_PLUGIN_TARGETS`),
  or internal `//talOS/node:*` targets (anything in `//talOS/node:*` other than
  `//talOS/node:node`);
- structural Bazel visibility enforcement (RULES.md 2): privileged
  internal targets (`//talOS/node:{access,access_hdr,loop_port}`,
  `//talOS/devices:{access,access_hdr}`,
  `//talOS/rtms:{rtms,wake,process_liveness}`,
  `//talOS/memory:{shared_memory,residency}`,
  `//talOS/events:{events,events_os,input_replay}`,
  `//talOS/hardware:codecs`,
  `//talOS/telemetry:{telemetry,channels}`, `//talOS/teleop:teleop`,
  `//talOS/node_api:node_api`, `//talOS/bridge:node_lib`,
  `//talOS/introspection:{registry,reporter}`, `//talOS/launcher:launcher_lib`,
  `//talOS/hardware:hardware`, `//talOS/ipc:ipc`, and every `cc_library`,
  `cc_shared_library`, `cc_import`, or `alias` under
  `//talOS/simulation/mujoco/...` outside `MUJOCO_PUBLIC_PLUGIN_TARGETS`) are
  never `//visibility:public` or `//:__subpackages__`, confined MuJoCo targets
  are never visible outside `//talOS/simulation/mujoco/...`, and none are
  visible to robot/example/bench/scaffold golden node packages (except
  `//talOS/hardware:hardware` and `//talOS/ipc:ipc` for
  `//bench/main_processor/swerve_module` which hosts
  the standalone `:send_target` CLI).

The C++ source scan (also run standalone via `--source-only` in
`tools/source_lints.sh`) walks every tracked file under `bench/`, `examples/`,
`tools/scaffold_testdata/`, and any other robot package outside `talOS/`,
`third_party/`, `controller_processor/`, `studio/` and `tools/` (skipping only
an explicit list of non-C++ basenames/suffixes, unless referenced via BUILD
`hdrs`/`textual_hdrs`, and failing closed on symlinks, unreadable, or non-UTF-8
files), plus every `BUILD`, `BUILD.bazel`, and `.bzl` file under the same
roots, and refuses from the start (RULES.md 2):

- `#include` (or `#include_next`, quote or angle-bracket, after comment
  stripping, line-continuation splicing — reverted inside raw strings per
  C++11+ — and path normalization) of
  `talOS/node/access.h`, `talOS/node/internal.h`, `talOS/devices/access.h`,
  `talOS/rtms/...`, `talOS/ipc/...`, `talOS/memory/...`,
  `talOS/hardware/{config_error,config_wire,endpoint,feedback,gate,gateway,messages,packet,sim_backend,sim_physics,sim_plant}.h`,
  `talOS/hardware/request...`, `talOS/events/{event_loop_base,handles,input_replay,realtime_event_loop,replay_event_loop,simulated_event_loop,wake_channel_wait}.h`,
  `talOS/events/os/...`, `talOS/simulation/{schedules,gateway_main}.h`,
  `talOS/simulation/mujoco/...`, `talOS/telemetry/{channels,node}.h`,
  `talOS/teleop/node.h`, `talOS/node_api/...`, `talOS/bridge/node.h`,
  `talOS/introspection/{registry,reporter}.h`, non-C++ filenames
  (`NON_CPP_BASENAMES`, `NON_CPP_SUFFIXES`, and `.txt`, case-insensitive) that
  could hide headers from source discovery, and computed `#include MACRO`
  directives that cannot be verified statically;
- non-comment, non-string references to `AllowUntargetedOutputs` (RULES.md 1,
  non-test, non-`NON_NODE_CLI_FILES` robot C++ sources) and `TargetEnvelope`
  (RULES.md 8, non-test, non-`NON_NODE_CLI_FILES` robot C++ sources);
- non-comment, non-string references to `NodeAccess`, `add_hardware_request`,
  `add_target_lane_publisher`, `add_internal_driver_station_subscription`,
  `mark_driver_station_reader`, `HardwareAccess`, or `note_live_target`,
  preprocessor token-pasting
  operators `##` and `%:%:` (which could otherwise assemble them), and C++
  trigraphs (`??[=/'()!<>-]` in code and comments, plus `??/` in string/char
  literals where it can escape quotes or splice lines under trigraph-enabling
  flags);
- Starlark string constants (and constant concatenations) in `BUILD`,
  `BUILD.bazel`, and `.bzl` files that carry those forbidden symbols, token
  pasting, C++ trigraphs, universal character names (`\\uXXXX`/`\\UXXXXXXXX`),
  forbidden header paths, or `-include`/`-imacros`/
  `-trigraphs`/`-ftrigraphs`/`-ansi`/`-fms-extensions`/`-fms-compatibility`/
  `-I`/`-iquote`/`-isystem`/`-cxx-isystem`/`-idirafter`/`--include-directory`/
  `-iwithprefix`/`-iwithsysroot`/`-isysroot`/`--sysroot`/`-iprefix`/
  `-iframework`/`-iframeworkwithsysroot` compiler flags (joined, separate, or
  via `-Wp,`/`-Xclang`), as well as non-empty (or dynamic/mutated)
  `includes = ...` keyword arguments and dynamic/mutated `**kwargs` splats
  (outside unmodified `.bzl` macro `**kwargs` pass-through) that can add
  `-isystem` include search paths.

It also refuses, in every tracked `BUILD`, `BUILD.bazel` and `.bzl` file
outside `talOS/simulation/mujoco/` (talOS/ and tools/ included), a string
constant (or constant concatenation, format or join) that is a `@mujoco`
label (including Bzlmod canonical labels), a `load` from `@mujoco` or
`//talOS/simulation/mujoco`, and a `repo_name` / `use_repo` alias in any
`MODULE.bazel` or `*.MODULE.bazel` file: only that package may depend on MuJoCo
(docs/METHODOLOGY.md §13). In standalone robot repositories checked with
`--root` (full Bazel-query or `--source-only`), a verified MuJoCo gateway
plugin package (one whose
`BUILD`/`BUILD.bazel` loads and calls `talos_mujoco_gateway` from
`@talos//talOS/build:mujoco.bzl`, contains no node rule, and exports no
`cc_library`/`cc_import`/`cc_shared_library`/`objc_library`/`alias` outside
that package) may depend on `@mujoco` and `MUJOCO_PUBLIC_PLUGIN_TARGETS` in its
`BUILD`/`BUILD.bazel` and include `talOS/simulation/mujoco/{game,world_rules}.h`
(plus `talOS/simulation/mujoco/plant.h` in `*_test.cc`/`*_test.h` only); every
other package and `.bzl` file remains strictly confined.

In standalone robot repositories (where `talOS/` is consumed as an external
Bzlmod repository such as `@talos` rather than living in the main workspace),
full Bazel-query mode (`--root DIR`, without `--source-only`) also enforces
the robot-repo Bazel layer invariants over `//...`:
- node isolation: each node package directly depends on no rule of another
  node package except `SHARED_GENERATORS` (`talos_messages`,
  `talos_cc_shared_node`);
- non-node consumers: outside node packages, only `testonly` targets may link
  a node package's rules other than `SHARED_GENERATORS + NODE_GENERATORS`;
- MuJoCo confinement: outside verified standalone MuJoCo gateway plugin
  packages, no rule (including `cc_binary`, `cc_test`, `cc_shared_library`,
  `objc_library`, and `alias`) may directly depend on confined MuJoCo C++
  libraries (`MUJOCO_CONFINED_KINDS`) under `@talos//talOS/simulation/mujoco/...`;
- direct talOS bypass dependencies: non-`testonly` `cc_library`, `alias`,
  `talos_cc_node`, and `talos_cc_shared_node` targets never depend directly on
  `@talos//talOS/...` `FORBIDDEN_NODE_DEPS` (excluding `@talos//talOS/node:node`,
  and allowing non-`testonly` `MUJOCO_PUBLIC_PLUGIN_TARGETS` inside verified
  standalone MuJoCo gateway plugin packages only).
Standalone Bazel-query mode fails closed if `bazel` is missing, if `bazel mod
dump_repo_mapping` cannot resolve the external `talos` repository, if `bazel
query` fails or sees no node packages, if the control query sees no direct
dependency from workspace nodes onto `@talos//talOS/node:node` or
`@talos//talOS/python:talos`, or if the workspace rules or forbidden `@talos`
target sets come back empty.

It also reads every tracked `.py` file in the same robot trees, their tests
included (run_python_checks; robot tests have the public talos.testing and
talos.parity), and refuses a reach past the public `talos` API: an import,
`from` import, attribute, `getattr`/`hasattr` with a literal name, or
`import *` that names a private module or name (a leading underscore, such
as `talos._abi` or `talos._messages`), or the C ABI binding `lib` that
`talos` and its public modules import from `talos._abi` without exporting
it; `vars()` or a computed `getattr` on a talos module; a string (or
bytes) naming a private talos module (an `importlib.import_module`,
`__import__` or `sys.modules` literal); a string naming libtalos_node, or a
C ABI entry point (`talos_*` from talOS/node_api/node_api.h) by name, which
a vendored copy of the binding or a symbol lookup would use; a robot module
named `talos`; and a file that does not parse (fail closed). For non-test,
non-`NON_NODE_CLI_FILES` Python files in those trees, it also refuses
`allow_untargeted_outputs` (RULES.md 1) and `TargetEnvelope` /
`_target_envelope` (RULES.md 8) via AST checks. The C ABI
itself still refuses `/hw/request` topics, output setters outside
`update()` and unarmed `teleop` lanes; what a private import adds is a
forged schema identity (`talos_node_publish` with any name and hash) and
raw pointers and sizes the wrapper never passes.

It also refuses a reach through an object rather than a talos name
(_scan_python_objects), and refuses outright what it cannot follow:
- an attribute, or a `getattr`/`hasattr`/`setattr`/`delattr` literal,
  that hands over a module's or frame's variables (`__globals__`,
  `__dict__`, `__defaults__`, `f_globals`, ...: PYTHON_STATE_ATTRS), reads
  or writes fields by a run-time name or binds a function to another object
  (`__getattribute__`, `__getstate__`, `__reduce_ex__`, `__get__`,
  `__self__`, `__subclasses__`, ...: PYTHON_REFLECTION_ATTRS), or assigns
  `__class__`; `__class__`, `__mro__` and `__module__` give only a class or
  a module's name, so they pass;
- a private field (`_name`) that matches a talos private name
  (`talos_private_names`; any private name when that set is unavailable) of
  an object the file may not have made: a talos object, a parameter, an
  exception, `super()`, a value a call may have stored in a container or
  another argument, a same-file function's result, an attribute of any
  object the file gives such a value, or a `self`/`cls` that is not a
  method's own receiver (a lambda's, a module function's, a staticmethod's)
  or belongs to a class extending a talos class (directly or through the
  file's classes); such a subclass may use only private names it assigns
  itself and talos does not. A private name not used by talos on an object
  that is not a talos module (`other._x`) passes, while any private
  attribute on a talos module/class or any talos private name on a foreign
  object still fails. A comprehension, lambda, decorator, walrus, `match`
  capture or keyword pattern, `with`, `for` or unpacking passes the value on
  and is followed (a least fixpoint over the file);
- a computed `getattr` on such an object (or on a talos module), unless the
  name iterates a talos message type's `fields` or a literal tuple of
  strings (directly or through an unmutated constant tuple binding, with
  every element judged by the same attribute rules), and a
  `str.format`/`format_map` whose format string is not a literal or has a
  field reading `._name`;
- `eval`, `exec`, `compile`, `globals`, `locals`, `vars`, `__builtins__`,
  `__loader__`, `__spec__`; `getattr` and its kin, `__import__`,
  `importlib.import_module` and `operator.attrgetter`/`methodcaller` other
  than called directly (an alias, a `functools.partial`, a `map`), and the
  last two with anything but a literal public name;
- the modules `builtins`, `code`, `codeop`, `imp`, `pkgutil`, `runpy`,
  `zipimport`, `importlib.util`/`machinery`/`abc` and every importlib
  member but `import_module`, `reload`, `invalidate_caches`, `resources`
  and `metadata`; `ctypes`, `_ctypes` and `cffi`, which read and write the
  process's memory (a native library is a C++ node's); `from_address` on
  anything;
- `gc.get_objects`/`get_referents`/`get_referrers`/`garbage`, the inspect
  functions that return a module, members or a frame, `types.MethodType`,
  `string.Formatter`, by attribute or by name; `gc`, `inspect`, `importlib`,
  `operator`, `string`, `sys` and `types` as a value or by `import *`;
  `sys.modules` but by a literal name;
- a talos module used as a value (`x = talos`, `reload(talos)`), and an
  assignment to an attribute of a talos module or class;
- a method of the file's classes reached through its class (its name, an
  alias, a container, a function result, `type()`, `__class__`, `cls`)
  other than called as `Class.method(self, ...)`, since it would run with
  any object as self;
- `importlib.import_module` or `__import__` of a computed name, of any
  talos module (an import statement is what the check follows), or of a
  refused module, with a relative name against a computed package failing
  closed.
Not seen: a talos object or module reached through a module of the robot's
own (the scan reads one file at a time: an object imported from it, or a
value its function returns, is the file's own), a relative `import`
statement, which names the robot's own package, a third-party module that
hands over raw memory or another module's namespace (`numpy.ctypeslib`, a
library re-exporting `builtins`), the process's memory read through a file
(`/proc/self/mem`), and a talos object's state read back from its pickled
bytes. A taint the file cannot see is no finding; a construct that could
carry one it cannot follow is.

Structural enforcement (RULES.md 2): Bazel visibility (checked above
for every restricted target) prevents robot node code from depending on
privileged internal or transport targets, and `implementation_deps` on
`//talOS/node:node` and `//talOS/devices:devices` excludes their headers from
downstream robot-node compile sandboxes. Every restricted target is visible
to every talOS package, so any talOS library robot code may depend on could
hand one on through its own `deps`. Bazel queries do not tell
`implementation_deps` from `deps` in a path, so both modes read the BUILD
files instead (run_public_library_deps_checks): from every non-testonly
talOS library, alias or message macro target whose visibility admits robot
code (public, a robot, example or bench package, tools/scaffold_testdata,
a package_group; //talOS/node:node and //talOS/devices:devices must be
among them), they refuse a privileged target (any restricted one above)
reached through `deps`. The walk follows `deps` transitively through every
rule of this repository they name, and an alias by its `actual`, in the
same package or another, chained, since a `deps` edge hands on the headers
of everything its target's own `deps` reach (a public wrapper library whose
`deps` hold a privileged target gives robot code its include path as a
direct dep would). It also reads the file attributes (FILE_ATTRS: a
library's `hdrs`, `textual_hdrs` and `srcs`, a filegroup's or genrule's
`srcs`, a genrule reached by an output's name) and refuses a privileged
target's own file reached there, since a header listed in a public
library's `hdrs` reaches robot code with no `deps` edge; and it refuses an
`exports_files` visible to robot code that exports one, and a `glob()` in
a file attribute in a package holding a privileged target (fail closed).
A header a privileged target shares with a library of its package that
declares it in `hdrs`, joined to it by a dependency either way, is that
library's unless the source scan forbids robot code to include its path
(//talOS/hardware:codecs re-lists :config's config.h). talos_messages is read
as its definition in
talOS/build/contract.bzl expands it, from that body on every run, and
flatbuffer_cc_library as handing on its `deps` (its own are @flatbuffers
targets). It fails closed on a missing or unparsable BUILD file, a talOS
rule of a kind it does not know (a macro may make a library) or with a
computed name or visibility, a reached rule not found exactly once (made by
a comprehension), a kind other than the native or rules_cc
`cc_library`/`objc_library`, a native `alias` or the two macros, and a
`deps` or `actual` that is not string constants (a loaded name,
`**kwargs`, a select() of anything but a dict literal of such lists); a
select() of a dict literal counts every branch, so a privileged target in
any configuration's branch is refused. It guarantees that no `deps`/`actual`
path from a talOS target robot code may depend on, within this repository's
BUILD text, reaches a restricted target; an `implementation_deps` edge ends
a path, since it hands on no header. Not walked: testonly targets (only a
test can depend on one, and robot tests reach framework internals through
//talOS/node:testing by design), binaries, tests, shared libraries and
nodes (robot code takes no header from them), and the restricted targets
themselves. Left to the Bazel checks above (the full form, which CI runs):
a restricted target's own visibility, which keeps robot packages from
depending on it directly; a robot library outside talOS/ wrapping one its
package may see (the direct-dependency check); and the link graph, which
carries the privileged targets by design. The static source scan provides
fast defense-in-depth in `tools/source_lints.sh` without requiring Bazel.

A well-formed query that sees nothing would pass every check it judges, so
the Bazel checks also fail closed on their own blindness (run_controls):
three dependencies ARCHITECTURE.md requires (talOS/devices reaches talOS/node;
non-testonly talOS/trajectory depends directly on talOS/geometry and on
talOS/dynamics) must come
back through the same queries, each shape of set the checks render (its
filters) must match a target in at least one check, and the visibility
queries must report the public `//talOS/node:node`.

ALLOWLIST holds any Bazel exceptions (empty). NON_NODE_CLI_FILES
maps non-node CLI binaries
that sit beside a node package to the exact transport/wire headers they may
include (never exempting `NodeAccess`, `HardwareAccess`, `node/access.h`,
`node/internal.h`, `devices/access.h`, `add_hardware_request`,
`note_live_target`, token pasting, trigraphs, non-C++ includes or computed
includes). Both may only shrink
entry by entry: a stale entry fails the check, so it is deleted with the fix.
Prints each violation; exits 1 on a violation or a stale entry.
"""

import argparse
import ast
import dataclasses
import fnmatch
import json
import os
import posixpath
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

try:  # under Bazel the workspace root is on sys.path
    from tools import bazel_query
except ModuleNotFoundError:  # python3 tools/<script>.py: tools/ is sys.path[0]
    import bazel_query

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
    "talOS/simulation",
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
    "talOS/trajectory",
)

# Robot code and what sits beside talOS; talOS never depends on them. An
# in-tree robot (robot_roots) joins it, NODE_ROOTS and CC_NODE_DEP_ROOTS
# without being listed. tools/scaffold_testdata holds new_subsystem's
# goldens, scaffolded robot nodes built by `bazel build //...`.
OUTSIDE_TALOS = ("bench", "controller_processor", "examples", "studio",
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

# Where robot, example and bench node packages live, and the scaffold
# goldens, which are robot nodes as new_subsystem writes them.
NODE_ROOTS = ("bench", "examples", "tools/scaffold_testdata")
NODE_GENERATORS = ("talos_cc_node", "talos_py_node", "talos_cc_shared_node")

# Where non-testonly C++ nodes and node libraries outside talOS/ live for the
# RULES.md 2 direct-dependency check.
CC_NODE_DEP_ROOTS = ("bench", "examples", "tools/scaffold_testdata")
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
# :plant_testing is testonly so only external rules tests can link it, and
# run_public_library_deps_checks enforces that none of the non-testonly
# targets leak confined MuJoCo or framework internals through `deps`.
MUJOCO_PUBLIC_PLUGIN_TARGETS = frozenset({
    "talOS/simulation/mujoco:world_rules",
    "talOS/simulation/mujoco:game",
    "talOS/simulation/mujoco:no_game_rules",
    "talOS/simulation/mujoco:gateway_runner",
    "talOS/simulation/mujoco:plant_testing",
})
MUJOCO_PLUGIN_NON_TESTONLY_TARGETS = tuple(sorted(
    t for t in MUJOCO_PUBLIC_PLUGIN_TARGETS
    if t != "talOS/simulation/mujoco:plant_testing"
))

# Privileged framework libraries outside the stack's transport layers: no
# node depends on one directly, and none is visible to a node package. Both
# FORBIDDEN_NODE_DEPS and RESTRICTED_INTERNAL_TARGETS list them.
_PRIVILEGED_FRAMEWORK_LIBRARIES = (
    "talOS/events:events",
    "talOS/events:events_os",
    "talOS/events:input_replay",
    "talOS/hardware:codecs",
    "talOS/telemetry:telemetry",
    "talOS/telemetry:channels",
    "talOS/teleop:teleop",
    "talOS/node_api:node_api",
    "talOS/bridge:node_lib",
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
    "talOS/hardware:hardware",
    "talOS/node:*",
    "talOS/devices:access",
    "talOS/devices:access_hdr",
    "talOS/simulation/mujoco/...",
    *_PRIVILEGED_FRAMEWORK_LIBRARIES,
)
FORBIDDEN_NODE_DEPS_EXCLUDE = ("talOS/node:node",)

# Targets that must never be //visibility:public and must not be visible to
# robot/example/bench node packages (structural RULES.md 2 enforcement).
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
)
REVIEW_FORBIDDEN_TRANSITIVE_DEPS = (
    "talOS/rtms:rtms",
    "talOS/rtms:wake",
    "talOS/ipc/...",
    "talOS/protocol:protocol",
    "talOS/hardware:hardware",
    "talOS/memory:shared_memory",
    "talOS/bridge:node_lib",
    "talOS/bridge:hardware_node",
    "talOS/node/...",
    "talOS/devices/...",
)

# Generated targets another package may depend on: messages, and C++ nodes
# exported for talos.cpp_node (ARCHITECTURE.md "Allowed dependencies").
SHARED_GENERATORS = ("talos_messages", "talos_cc_shared_node")

# (from, to) -> reason. Must remain empty; any stale entry fails the check.
ALLOWLIST = {}

# C++ source bypass scan (RULES.md 2, REQ-SAFE-27).
# Every tracked C++ file under SCANNED_SOURCE_ROOTS is scanned (regardless of
# what macros its BUILD uses), as is any file outside EXCLUDED_SOURCE_PREFIXES
# (e.g. a standalone robot repository at the workspace root or a `<robot>/` dir).
SCANNED_SOURCE_ROOTS = (
    "bench/",
    "examples/",
    "tools/scaffold_testdata/",
)
EXCLUDED_SOURCE_PREFIXES = (
    "talOS/",
    "third_party/",
    "controller_processor/",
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
})
NON_CPP_BASENAMES_LOWER = frozenset(b.lower() for b in NON_CPP_BASENAMES)
# Refused as `#include` targets even though `.txt` files under scanned roots
# are still scanned as C++ (prevents smuggling via cross-package/generated
# non-C++ files that discovery skips or does not reach).
FORBIDDEN_INCLUDE_SUFFIXES = NON_CPP_SUFFIXES | frozenset({".txt"})

INCLUDE_DIRECTIVE_RE = re.compile(
    r"^[ \t\v\f]*(?:#|%:)[ \t\v\f]*(include(?:_next)?|import)\b(.*)$")
HEADER_NAME_RE = re.compile(r'^(?:"([^"]*)"|<([^>]*)>)')
TOKEN_PASTE_RE = re.compile(r"##|%:%:")
TRIGRAPH_RE = re.compile(r"\?\?[=/'()!<>-]")
UCN_RE = re.compile(r"\\(?:u[0-9a-fA-F]{4}|U[0-9a-fA-F]{8})")
FORBIDDEN_COPT_FLAG_RE = re.compile(
    r"^(?:--?(?:include|imacros|f?trigraphs|fms-(?:extensions|compatibility)|"
    r"iquote|(?:cxx-)?isystem|idirafter|iwithprefix|iwithsysroot|"
    r"isysroot|sysroot|iprefix|iframework(?:withsysroot)?|ansi$)|-I)"
)
FORBIDDEN_COPT_ADJACENT_FLAGS = frozenset({
    "-include", "--include",
    "-imacros", "--imacros",
    "-I",
    "-iquote", "--iquote",
    "-isystem", "--isystem",
    "-cxx-isystem", "--cxx-isystem",
    "-idirafter", "--idirafter",
    "--include-directory", "--include-directory-after",
    "-iwithprefix", "-iwithprefixbefore", "-iwithsysroot",
    "-isysroot", "--isysroot", "--sysroot",
    "-iprefix", "-iframework", "-iframeworkwithsysroot",
})
STARLARK_COPT_JOINED_RE = re.compile(r"^--?(?:include|imacros)=?(.+)$")
STARLARK_PATH_TOKEN_RE = re.compile(r"[^\s\"'<>(),;=]+")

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
    "talOS/hardware/messages.h",
    "talOS/hardware/packet.h",
    "talOS/hardware/sim_backend.h",
    "talOS/hardware/sim_physics.h",
    "talOS/hardware/sim_plant.h",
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
    "talos/simulation/mujoco/game.h",
    "talos/simulation/mujoco/world_rules.h",
})
MUJOCO_PLUGIN_TEST_CPP_HEADERS_LOWER = (
    MUJOCO_PLUGIN_CPP_HEADERS_LOWER | frozenset({
        "talos/simulation/mujoco/plant.h",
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
# RULES.md 1 & RULES.md 8 symbols enforced on non-test, non-CLI robot C++
# sources (tests/fixtures may call AllowUntargetedOutputs and inspect
# TargetEnvelope; NON_NODE_CLI_FILES entries such as send_target.cc may
# assemble TargetEnvelope directly).
ROBOT_SAFETY_CPP_SYMBOLS = (
    ("AllowUntargetedOutputs",
     re.compile(r"\bAllowUntargetedOutputs\b"),
     "forbidden-untargeted-outputs",
     "references `AllowUntargetedOutputs` (robot nodes must gate outputs on a "
     "live `talos::Target` instead of calling `AllowUntargetedOutputs`)",
     "RULES.md 1 / REQ-SAFE-42"),
    ("TargetEnvelope",
     re.compile(r"\bTargetEnvelope\b"),
     "forbidden-target-envelope",
     "references `TargetEnvelope` (target lanes must be read through "
     "`talos::Target` and written through `talos::TargetLane`, never raw "
     "`TargetEnvelope`)",
     "RULES.md 8"),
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


def checks(node_packages, robots=()):
    """Every check, given the robot, example and bench node packages and the
    in-tree robots' roots (robot_roots)."""
    outside_talos = OUTSIDE_TALOS + tuple(
        r for r in robots if r not in OUTSIDE_TALOS)
    node_roots = NODE_ROOTS + tuple(r for r in robots if r not in NODE_ROOTS)
    cc_node_dep_roots = CC_NODE_DEP_ROOTS + tuple(
        r for r in robots if r not in CC_NODE_DEP_ROOTS)
    result = []
    for i, (layer, packages) in enumerate(STACK):
        above = [p for _, higher in STACK[i + 1:] for p in higher]
        above += ON_THE_STACK
        exclude = ()
        if layer == "node":
            above.append(HARDWARE)
            exclude = (HARDWARE_CONFIG,)
        elif layer != "devices":
            above.append(HARDWARE)
        for package in packages:
            result.append(Check(f"{layer} layer below {', '.join(above)}",
                                recursive(package),
                                tuple(recursive(p) for p in above),
                                exclude=exclude))
    result.append(Check("talOS/ below robots, examples, bench and studio",
                        "talOS/...",
                        tuple(recursive(p) for p in outside_talos)))
    result.append(Check(
        "talOS/dynamics depends on no other talOS/ package",
        "talOS/dynamics/...", ("talOS/...",), kind="direct",
        exclude=("talOS/dynamics/...",),
        source=Set(("talOS/dynamics/...",), rules_only=True,
                   except_testonly=True)))
    result.append(Check(
        "talOS/geometry below talOS/trajectory",
        "talOS/geometry/...",
        ("talOS/trajectory/...",)))
    result.append(Check(
        "talOS/trajectory depends within talOS/ only on talOS/geometry and talOS/dynamics",
        "talOS/trajectory/...", ("talOS/...",), kind="direct",
        exclude=("talOS/trajectory/...", "talOS/geometry/...",
                 "talOS/dynamics/..."),
        source=Set(("talOS/trajectory/...",), rules_only=True,
                   except_testonly=True)))
    result.append(Check(
        "only talOS/simulation/mujoco/... links its C++ libraries",
        "outside-mujoco",
        ("talOS/simulation/mujoco/...",),
        kind="direct",
        only_kinds=MUJOCO_CONFINED_KINDS,
        source=Set(
            ("talOS/...",) + tuple(recursive(p) for p in outside_talos),
            exclude=("talOS/simulation/mujoco/...",),
            rules_only=True,
        ),
    ))
    result.append(Check(
        "talOS/python reaches talOS only through talOS/node_api",
        "talOS/python/...", ("talOS/...",), kind="direct",
        exclude=tuple(recursive(p) for p in ("talOS/python",) +
                      PYTHON_GATEWAYS),
        except_generators=("talos_cc_shared_node",)))
    for package in node_packages:
        others = tuple(f"{p}:*" for p in node_packages if p != package)
        if others:
            result.append(Check(
                f"node package {package} shares only messages", f"{package}:*",
                others, kind="direct", rules_only=True,
                except_generators=SHARED_GENERATORS))
    every_node = tuple(f"{p}:*" for p in node_packages)
    for root in node_roots:
        if not every_node:
            break
        # Node binaries are executables a bundle carries, not a class.
        result.append(Check(
            f"only testonly targets outside node packages under {root} link "
            f"a node", recursive(root), every_node, kind="direct",
            rules_only=True,
            except_generators=SHARED_GENERATORS + NODE_GENERATORS,
            source=Set((recursive(root),), every_node, rules_only=True,
                       except_testonly=True)))
    result.append(Check(
        "C++ nodes and libraries outside talOS/ never depend directly on "
        "raw transport, hardware wire or internal node targets (RULES.md 2)",
        "outside-talOS-cc-nodes",
        FORBIDDEN_NODE_DEPS,
        kind="direct",
        exclude=FORBIDDEN_NODE_DEPS_EXCLUDE,
        source=Set(
            tuple(recursive(r) for r in cc_node_dep_roots),
            only_kinds=("cc_library",),
            only_generators=CC_NODE_GENERATORS,
            except_testonly=True,
        ),
    ))
    # REQ-SAFE-35: studio/review is an offline log viewer.
    result.append(Check(
        "studio/review has no direct dependency on talOS/rtms, talOS/ipc, "
        "talOS/protocol or talOS/bridge (REQ-SAFE-35)",
        "studio/review/...",
        REVIEW_FORBIDDEN_DIRECT_DEPS,
        kind="direct",
        source=Set(("studio/review/...",), rules_only=True,
                   except_testonly=True),
    ))
    result.append(Check(
        "studio/review has no transitive dependency on RTMS, IPC, UDP "
        "protocol, hardware UDP endpoint, shared_memory, bridge runtime or "
        "node/devices (REQ-SAFE-35)",
        "studio/review/...",
        REVIEW_FORBIDDEN_TRANSITIVE_DEPS,
        kind="path",
        source=Set(("studio/review/...",), rules_only=True,
                   except_testonly=True),
    ))
    # REQ-SAFE-35: studio/auto is an offline path/routine builder.
    result.append(Check(
        "studio/auto has no direct dependency on talOS/rtms, talOS/ipc, "
        "talOS/protocol or talOS/bridge (REQ-SAFE-35)",
        "studio/auto/...",
        REVIEW_FORBIDDEN_DIRECT_DEPS,
        kind="direct",
        source=Set(("studio/auto/...",), rules_only=True,
                   except_testonly=True),
    ))
    result.append(Check(
        "studio/auto has no transitive dependency on RTMS, IPC, UDP "
        "protocol, hardware UDP endpoint, shared_memory, bridge runtime or "
        "node/devices (REQ-SAFE-35)",
        "studio/auto/...",
        REVIEW_FORBIDDEN_TRANSITIVE_DEPS,
        kind="path",
        source=Set(("studio/auto/...",), rules_only=True,
                   except_testonly=True),
    ))
    return result


def controls():
    """Checks whose result must NOT be empty: dependencies ARCHITECTURE.md
    requires, asked through the same render() and backend calls as the
    checks (a path, and a direct dependency from a filtered source set), so
    a query that cannot see a dependency fails the run instead of passing
    every check it judges."""
    return (
        Check("control: talOS/devices depends on talOS/node",
              "talOS/devices/...", ("talOS/node/...",)),
        Check("control: non-testonly talOS/trajectory depends directly on "
              "talOS/geometry",
              "talOS/trajectory/...", ("talOS/geometry/...",), kind="direct",
              source=Set(("talOS/trajectory/...",), rules_only=True,
                         except_testonly=True)),
        Check("control: non-testonly talOS/trajectory depends directly on "
              "talOS/dynamics",
              "talOS/trajectory/...", ("talOS/dynamics/...",), kind="direct",
              source=Set(("talOS/trajectory/...",), rules_only=True,
                         except_testonly=True)),
    )


# The public node API every node package sees (the visibility controls).
PUBLIC_NODE_API = "talOS/node:node"


def _set_shape(target_set):
    """What render() makes of a Set besides its patterns: its filters."""
    return (bool(target_set.exclude), target_set.rules_only,
            target_set.except_generators, target_set.except_testonly,
            target_set.only_kinds, target_set.only_generators)


def run_controls(backend, all_checks, node_samples, out=sys.stdout):
    """Fails closed when the queries could not see a violation: a control
    (controls()) that comes back empty, a shape of set (its filters,
    _set_shape) of which no check's set matches any target, or the
    visibility queries not seeing the public node API. Returns the failure
    count."""
    failures = 0
    for control in controls():
        if not control.search(backend, control.to):
            failures += 1
            source = control.source or Set((control.frm,))
            print(f"VIOLATION {control.name} ({render(source)} to "
                  f"{render(control.target_set(control.to))}): the query "
                  f"found nothing, so every check it judges would pass "
                  f"vacuously (fail closed)", file=out)
    by_shape = {}
    for check in all_checks:
        for target_set in (check.source or Set((check.frm,)),
                           check.target_set(check.to)):
            by_shape.setdefault(_set_shape(target_set), []).append(
                (check.name, target_set))
    for sets in by_shape.values():
        if not any(backend.members(target_set) for _, target_set in sets):
            failures += 1
            name, target_set = sets[0]
            print(f"VIOLATION no target matches any set shaped like "
                  f"{render(target_set)} (in {name} and {len(sets) - 1} "
                  f"more): the checks over those sets would pass vacuously "
                  f"(fail closed)", file=out)
    if not backend.public_targets((PUBLIC_NODE_API,)):
        failures += 1
        print(f"VIOLATION control: the public-visibility query does not "
              f"report //{PUBLIC_NODE_API} (fail closed)", file=out)
    for pkg, target in sorted(node_samples.items())[:1]:
        if not backend.visible_to(target, (PUBLIC_NODE_API,)):
            failures += 1
            print(f"VIOLATION control: the visibility query does not see "
                  f"//{PUBLIC_NODE_API} from //{pkg} ({target}) (fail "
                  f"closed)", file=out)
    return failures


def strip_pattern(pattern):
    """The package a single-package or recursive pattern names."""
    return pattern.removesuffix("/...").removesuffix(":*")


def run(backend, out=sys.stdout, robots=()):
    """Runs every Bazel check against `backend`, with the in-tree robots'
    roots (robot_roots; `backend` discovers their node packages); returns the
    failure count."""
    failures = 0
    used = set()
    node_samples = backend.node_sample_targets()
    node_pkgs = sorted(node_samples.keys())
    if not node_samples:
        failures += 1
        print(f"VIOLATION no node packages discovered under NODE_ROOTS "
              f"({', '.join(NODE_ROOTS)}) (fail closed)", file=out)
    all_checks = checks(node_pkgs, robots)
    failures += run_controls(backend, all_checks, node_samples, out)
    for check in all_checks:
        frm = strip_pattern(check.frm)
        allowed = [t for t in check.to if (frm, strip_pattern(t)) in ALLOWLIST]
        unallowed = [t for t in check.to if t not in allowed]
        found = check.search(backend, unallowed) if unallowed else []
        if found:
            failures += 1
            what = "path" if check.kind == "path" else "direct dependencies"
            print(f"VIOLATION {check.name} ({check.frm}); {what}:", file=out)
            for label in found:
                print(f"  {label}", file=out)
        for t in allowed:
            entry = (frm, strip_pattern(t))
            used.add(entry)
            if not check.search(backend, [t]):
                failures += 1
                print(f"STALE allowlist entry {entry[0]} -> {entry[1]}: the "
                      f"dependency is gone; delete the entry", file=out)
    for frm, to in sorted(set(ALLOWLIST) - used):
        failures += 1
        print(f"STALE allowlist entry {frm} -> {to}: no check covers it",
              file=out)
    # Structural Bazel visibility checks (RULES.md 2): none of the
    # restricted targets (including every cc_library under
    # talOS/simulation/mujoco/... outside MUJOCO_PUBLIC_PLUGIN_TARGETS) may be
    # //visibility:public or //:__subpackages__, and node packages may not see
    # targets restricted to framework/CLI packages.
    mujoco_libs = tuple(
        label.removeprefix("//") for label in backend.mujoco_cc_libraries()
        if label.removeprefix("//") not in MUJOCO_PUBLIC_PLUGIN_TARGETS)
    restricted_internal = tuple(dict.fromkeys(
        RESTRICTED_INTERNAL_TARGETS + mujoco_libs))
    all_restricted = restricted_internal + RESTRICTED_WIRE_TARGETS
    public = backend.public_targets(all_restricted)
    if public:
        failures += 1
        print("VIOLATION restricted internal/transport targets must not be "
              "//visibility:public or //:__subpackages__ (RULES.md 2):",
              file=out)
        for label in public:
            print(f"  {label}", file=out)
    if mujoco_libs:
        exposed_mujoco = backend.mujoco_external_visibility(mujoco_libs)
        if exposed_mujoco:
            failures += 1
            print("VIOLATION talOS/simulation/mujoco C++ libraries must not "
                  "be visible outside talOS/simulation/mujoco/...:", file=out)
            for label in exposed_mujoco:
                print(f"  {label}", file=out)
    for pkg, target in sorted(node_samples.items()):
        forbidden = list(restricted_internal)
        if pkg not in WIRE_CLI_PACKAGES:
            forbidden.extend(RESTRICTED_WIRE_TARGETS)
        visible = backend.visible_to(target, forbidden)
        if visible:
            failures += 1
            print(f"VIOLATION restricted targets visible to node package "
                  f"//{pkg} ({target}) (RULES.md 2):", file=out)
            for label in visible:
                print(f"  {label}", file=out)
    visibility_checks = 1 + (1 if mujoco_libs else 0) + len(node_pkgs)
    if failures:
        print(f"{failures} layer check(s) failed (docs/DESIGN.md §3)",
              file=out)
    else:
        print(f"{len(all_checks) + visibility_checks} layer checks passed, "
              f"{len(ALLOWLIST)} allowlisted dependencies remain; their "
              f"queries see the {len(controls())} control dependencies, "
              f"the public node API and a target of every set shape",
              file=out)
    return failures


def standalone_checks(node_packages, talos_repo="@talos",
                      mujoco_plugin_packages=frozenset()):
    """Robot-repo Bazel layer checks for a standalone robot repository where
    `talOS` is consumed as an external repository (`talos_repo`, e.g.
    `"@talos"` or `"@@talos+"`)."""
    result = []
    for package in node_packages:
        others = tuple(f"//{p}:*" for p in node_packages if p != package)
        if others:
            pkg_name = package or "//"
            result.append(Check(
                f"node package {pkg_name} shares only messages",
                f"//{package}:*",
                others, kind="direct", rules_only=True,
                except_generators=SHARED_GENERATORS))
    every_node = tuple(f"//{p}:*" for p in node_packages)
    if every_node:
        # Node binaries are executables a bundle carries, not a class.
        result.append(Check(
            "only testonly targets outside node packages link a node",
            "//...", every_node, kind="direct",
            rules_only=True,
            except_generators=SHARED_GENERATORS + NODE_GENERATORS,
            source=Set(("//...",), every_node, rules_only=True,
                       except_testonly=True)))
    forbidden_deps = tuple(f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS)
    forbidden_exclude = tuple(
        f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS_EXCLUDE)
    plugin_patterns = tuple(
        f"//{p}:*" for p in sorted(mujoco_plugin_packages))
    result.append(Check(
        f"only verified MuJoCo gateway plugin packages link "
        f"{talos_repo}//talOS/simulation/mujoco/... C++ libraries",
        "standalone-outside-mujoco",
        (f"{talos_repo}//talOS/simulation/mujoco/...",),
        kind="direct",
        only_kinds=MUJOCO_CONFINED_KINDS,
        source=Set(
            ("//...",),
            exclude=plugin_patterns,
            rules_only=True,
        ),
    ))
    result.append(Check(
        "C++ nodes, libraries and aliases never depend directly on "
        "raw transport, hardware wire or internal node targets (RULES.md 2)",
        "standalone-cc-nodes",
        forbidden_deps,
        kind="direct",
        exclude=forbidden_exclude,
        source=Set(
            ("//...",),
            exclude=plugin_patterns,
            only_kinds=("cc_library", "alias"),
            only_generators=CC_NODE_GENERATORS,
            except_testonly=True,
        ),
    ))
    if plugin_patterns:
        plugin_allowed = tuple(
            f"{talos_repo}//{t}" for t in MUJOCO_PLUGIN_NON_TESTONLY_TARGETS)
        result.append(Check(
            "MuJoCo gateway plugin libraries and aliases never depend "
            "directly on confined MuJoCo internals, raw transport, hardware "
            "wire or internal node targets (RULES.md 2)",
            "standalone-mujoco-plugin-libs",
            forbidden_deps,
            kind="direct",
            exclude=forbidden_exclude + plugin_allowed,
            source=Set(
                plugin_patterns,
                only_kinds=("cc_library", "alias"),
                only_generators=CC_NODE_GENERATORS,
                except_testonly=True,
            ),
        ))
    return result


def standalone_controls(talos_repo="@talos"):
    """Checks whose result must NOT be empty in a standalone robot
    repository: workspace node rules must depend directly on
    `<talos_repo>//talOS/node:node` (C++ nodes) or
    `<talos_repo>//talOS/python:talos` (Python nodes), asked through the same
    render() and backend.direct() calls as the checks."""
    return (
        Check(
            f"control: standalone nodes depend directly on "
            f"{talos_repo}//talOS/node:node or "
            f"{talos_repo}//talOS/python:talos",
            "standalone-nodes",
            (f"{talos_repo}//talOS/node:node",
             f"{talos_repo}//talOS/python:talos"),
            kind="direct",
            source=Set(
                ("//...",),
                only_generators=NODE_GENERATORS,
                except_testonly=True,
            ),
        ),
    )


def run_standalone_controls(backend, talos_repo="@talos", out=sys.stdout):
    """Fails closed when standalone Bazel queries could not see a violation:
    the node->talos control query comes back empty, workspace rules_only set
    is empty, or the forbidden `@talos` target set matches nothing. Returns
    the failure count."""
    failures = 0
    for control in standalone_controls(talos_repo):
        if not control.search(backend, control.to):
            failures += 1
            source = control.source or Set((control.frm,))
            print(f"VIOLATION {control.name} ({render(source)} to "
                  f"{render(control.target_set(control.to))}): the query "
                  f"found nothing, so standalone checks would pass vacuously "
                  f"(fail closed)", file=out)
    workspace_rules = Set(("//...",), rules_only=True)
    if not backend.members(workspace_rules):
        failures += 1
        print(f"VIOLATION control: no rule target matches "
              f"{render(workspace_rules)} (fail closed)", file=out)
    forbidden_set = Set(
        tuple(f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS),
        exclude=tuple(
            f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS_EXCLUDE),
    )
    if not backend.members(forbidden_set):
        failures += 1
        print(f"VIOLATION control: no forbidden target matches "
              f"{render(forbidden_set)} (fail closed)", file=out)
    return failures


def run_standalone(backend, out=sys.stdout,
                   mujoco_plugin_packages=frozenset()):
    """Runs standalone robot-repository Bazel layer checks against `backend`;
    returns the failure count."""
    failures = 0
    talos_repo = backend.talos_repo_prefix()
    node_samples = backend.node_sample_targets()
    node_pkgs = sorted(node_samples.keys())
    if not node_samples:
        failures += 1
        print("VIOLATION no node packages discovered in standalone "
              "repository (//...) (fail closed)", file=out)
    plugin_overlap = sorted(set(node_pkgs) & set(mujoco_plugin_packages))
    for pkg in plugin_overlap:
        failures += 1
        print(f"VIOLATION package //{pkg} is both a node package and a "
              f"MuJoCo plugin package (fail closed)", file=out)
    effective_plugins = frozenset(mujoco_plugin_packages) - set(node_pkgs)
    all_checks = standalone_checks(
        node_pkgs, talos_repo=talos_repo,
        mujoco_plugin_packages=effective_plugins)
    failures += run_standalone_controls(
        backend, talos_repo=talos_repo, out=out)
    for check in all_checks:
        found = check.search(backend, check.to) if check.to else []
        if found:
            failures += 1
            what = "path" if check.kind == "path" else "direct dependencies"
            print(f"VIOLATION {check.name} ({check.frm}); {what}:", file=out)
            for label in found:
                print(f"  {label}", file=out)
    if failures:
        print(f"{failures} standalone layer check(s) failed "
              f"(docs/DESIGN.md §3)", file=out)
    else:
        print(f"{len(all_checks)} standalone layer checks passed "
              f"({len(node_pkgs)} node package(s)); their queries see the "
              f"standalone control dependencies and forbidden "
              f"{talos_repo} targets", file=out)
    return failures


def _format_pattern(pattern):
    """Formats a Set pattern as a Bazel query target pattern."""
    if pattern.startswith(("@", "//")):
        return pattern
    return f"//{pattern}"


def render(target_set):
    """The bazel query expression for a Set."""
    def union(patterns):
        return " + ".join(_format_pattern(p) for p in patterns)
    expr = union(target_set.include)
    if target_set.exclude:
        expr = f"({expr}) except ({union(target_set.exclude)})"
    if target_set.only_kinds or target_set.only_generators:
        parts = []
        if target_set.only_kinds:
            kinds = "|".join(f"^{k} rule$" for k in target_set.only_kinds)
            parts.append(f'kind("{kinds}", {expr})')
        if target_set.only_generators:
            generators = "|".join(target_set.only_generators)
            parts.append(
                f'attr(generator_function, "^({generators})$", {expr})')
        expr = " + ".join(parts)
    elif target_set.rules_only:
        expr = f"kind(rule, {expr})"
    if target_set.except_generators:
        generators = "|".join(target_set.except_generators)
        expr = (f"({expr}) except "
                f"attr(generator_function, \"^({generators})$\", {expr})")
    if target_set.except_testonly:
        expr = f"({expr}) except attr(testonly, 1, {expr})"
    return expr


_ANSI_STRIP_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\r")
_EXIT3_MAIN_REPO_PKG_RE = re.compile(
    r"^(?:error loading package|no such package|Skipping)\s+"
    r"'@@?(?:talos(?:[+~][^'/]*)?|_main)?//")
_EXIT3_WORKSPACE_REF_RE = re.compile(
    r"referenced by '(?:@@?(?:talos(?:[+~][^'/]*)?|_main)?)?//")
_EXIT3_EXTERNAL_TALOS_PATH_RE = re.compile(
    r"[/\\]external[/\\]talos(?:[+~][^/\\:]*)?[/\\]")
_EXIT3_DOTDOT_RE = re.compile(r"(?:^|[/\\])\.\.(?:[/\\]|$)")
_EXIT3_FATAL_RE = re.compile(r"^FATAL:")


def _exit_3_is_safe_external_only(stderr, cwd=None, protected_repos=()):
    """Fail-closed wrapper over `bazel_query.exit_3_is_external_only`.

    Also rejects main-repo apparent/canonical names (`@talos//`, `@@talos+//`,
    `@@_main//`, `@_main//`), single-`@` or main-repo `referenced by` clauses
    on any line (including multiline error continuations), `/external/talos+/`
    or `protected_repos` paths, errors under `cwd`, `..` path traversal inside
    `/external/` paths, and `FATAL:` lines."""
    if not bazel_query.exit_3_is_external_only(stderr):
        return False
    cwd_prefixes = ()
    if cwd is not None:
        cwd_prefixes = (
            os.path.realpath(cwd) + os.sep,
            os.path.abspath(cwd) + os.sep,
        )
    protected_pkg_res = []
    protected_ref_res = []
    protected_path_res = []
    for repo in protected_repos:
        if not repo:
            continue
        esc = re.escape(repo)
        protected_pkg_res.append(re.compile(
            rf"^(?:error loading package|no such package|Skipping)\s+"
            rf"'@@?{esc}//"))
        protected_ref_res.append(re.compile(
            rf"referenced by '@@?{esc}//"))
        protected_path_res.append(re.compile(
            rf"[/\\]external[/\\]{esc}[/\\]"))
    for raw_line in stderr.splitlines():
        line = _ANSI_STRIP_RE.sub("", raw_line).strip()
        if not line:
            continue
        if _EXIT3_FATAL_RE.match(line):
            return False
        if _EXIT3_WORKSPACE_REF_RE.search(line):
            return False
        if any(rx.search(line) for rx in protected_ref_res):
            return False
        if line.startswith("ERROR:"):
            body = line[len("ERROR:"):].strip()
            if cwd_prefixes and any(body.startswith(p) for p in cwd_prefixes):
                return False
            if _EXIT3_MAIN_REPO_PKG_RE.match(body):
                return False
            if any(rx.match(body) for rx in protected_pkg_res):
                return False
            path_part = body.split(":", 1)[0]
            if _EXIT3_EXTERNAL_TALOS_PATH_RE.search(path_part):
                return False
            if any(rx.search(path_part) for rx in protected_path_res):
                return False
            if ("external/" in path_part or "external\\" in path_part) and (
                    _EXIT3_DOTDOT_RE.search(path_part)):
                return False
    return True


def _workspace_package(label):
    """Package path of a main-workspace Bazel label (`//pkg:t`, `//:t`,
    `@@//pkg:t`, `@@_main//pkg:t`), or None for an external repository."""
    for prefix in ("@@_main//", "@_main//", "@@//", "@//", "//"):
        if label.startswith(prefix):
            return label[len(prefix):].split(":", 1)[0]
    return None


def _talos_repo_from_mapping(mapping):
    """Returns `(apparent_prefix, protected_repos)` for the external `talos`
    module from `bazel mod dump_repo_mapping ""`, or `(None, ())` if absent.
    `apparent_prefix` is e.g. `"@talos"` (or `"@<repo_name>"` when aliased)."""
    if not isinstance(mapping, dict):
        return None, ()
    matches = []
    for apparent, canonical in mapping.items():
        if not apparent or not isinstance(apparent, str):
            continue
        if not isinstance(canonical, str):
            continue
        if (canonical == "talos" or
                canonical.startswith(("talos+", "talos~"))):
            matches.append((apparent, canonical))
    if not matches:
        return None, ()
    matches.sort()
    chosen = next((m for m in matches if m[0] == "talos"), matches[0])
    protected = tuple(sorted({n for pair in matches for n in pair if n}))
    return f"@{chosen[0]}", protected


class Bazel:
    """Answers the checks with `bazel query` in the current workspace, whose
    in-tree robots' roots are `robots` (robot_roots), or in a standalone robot
    repository when `standalone=True`."""

    def __init__(self, robots=(), cwd=None, standalone=False):
        self.robots = tuple(robots)
        self.cwd = cwd
        self.standalone = standalone
        self._talos_repo = None
        self._protected_repos = ()

    def talos_repo_prefix(self):
        """Resolves the external `@talos` apparent repository prefix in a
        standalone Bzlmod workspace via `bazel mod dump_repo_mapping ""`."""
        if self._talos_repo is not None:
            return self._talos_repo
        try:
            proc = subprocess.run(
                ["bazel", "mod", "dump_repo_mapping", ""],
                cwd=self.cwd, capture_output=True, text=True, check=False)
        except FileNotFoundError as exc:
            raise RuntimeError(
                "bazel executable not found on PATH (fail closed)") from exc
        if proc.returncode != 0:
            sys.stderr.write(proc.stderr)
            raise RuntimeError(
                f"bazel mod dump_repo_mapping failed ({proc.returncode}) "
                f"(fail closed)")
        try:
            mapping = json.loads(proc.stdout)
        except json.JSONDecodeError as exc:
            raise RuntimeError(
                f"cannot parse bazel mod dump_repo_mapping output: {exc} "
                f"(fail closed)") from exc
        repo, protected = _talos_repo_from_mapping(mapping)
        if repo is None:
            raise RuntimeError(
                "cannot locate external talos repository in bazel mod "
                "dump_repo_mapping (fail closed)")
        self._talos_repo = repo
        self._protected_repos = protected
        return self._talos_repo

    def query(self, expr, output="label", allow_external_exit_3=True):
        # --keep_going: some external packages cannot load on every host
        # (opencv's Android branch); the query then exits 3 with every
        # other edge evaluated (docs/DEVELOPMENT.md §5). Fail closed if any
        # load/eval error occurs outside allowed external `@` repositories,
        # or on any exit 3 for local workspace queries (`allow_external_exit_3=False`).
        try:
            proc = subprocess.run(
                ["bazel", "query", "--keep_going", "--noimplicit_deps",
                 "--noshow_progress", f"--output={output}", expr],
                cwd=self.cwd, capture_output=True, text=True, check=False)
        except FileNotFoundError as exc:
            raise RuntimeError(
                "bazel executable not found on PATH (fail closed)") from exc
        if proc.returncode not in (0, 3):
            sys.stderr.write(proc.stderr)
            raise RuntimeError(f"bazel query failed ({proc.returncode}): "
                               f"{expr}")
        if proc.returncode == 3 and (
                not allow_external_exit_3 or
                not _exit_3_is_safe_external_only(
                    proc.stderr, cwd=self.cwd,
                    protected_repos=self._protected_repos)):
            sys.stderr.write(proc.stderr)
            raise RuntimeError(
                f"bazel query exited 3 with disallowed/non-external error: "
                f"{expr}")
        return [line for line in proc.stdout.splitlines() if line]

    def node_sample_targets(self):
        """One generated node rule label per node package under NODE_ROOTS
        (or under `//...` in a standalone robot repository)."""
        generators = "|".join(NODE_GENERATORS)
        if self.standalone:
            scope = "//..."
        else:
            scope = " + ".join(f"//{r}/..." for r in NODE_ROOTS + tuple(
                r for r in self.robots if r not in NODE_ROOTS))
        labels = sorted(self.query(
            f"attr(generator_function, \"^({generators})$\", {scope})",
            output="label", allow_external_exit_3=False))
        samples = {}
        for label in labels:
            pkg = _workspace_package(label)
            if pkg is None:
                raise RuntimeError(
                    f"unexpected external label from node discovery query: "
                    f"{label} (fail closed)")
            samples.setdefault(pkg, label)
        return samples

    def node_packages(self):
        return sorted(self.node_sample_targets().keys())

    def mujoco_cc_libraries(self):
        """Every `cc_library`, `cc_import`, or `alias` rule under
        `//talOS/simulation/mujoco/...`."""
        kinds = "|".join(f"^{k} rule$" for k in MUJOCO_CONFINED_KINDS)
        return sorted(self.query(
            f'kind("{kinds}", //talOS/simulation/mujoco/...)',
            output="label", allow_external_exit_3=False))

    def mujoco_external_visibility(self, targets):
        """Returns any target in `targets` whose Bazel visibility grants
        access outside `//talOS/simulation/mujoco/...` (including opaque
        `package_group` targets)."""
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        xml_text = "\n".join(self.query(
            expr, output="xml", allow_external_exit_3=False))
        root = ET.fromstring(xml_text)
        expected = {f"//{t}" for t in targets}
        seen = set()
        exposed = []
        for rule in root.findall("rule"):
            label = rule.get("name", "")
            seen.add(label)
            vis_list = None
            for child in rule:
                if child.tag == "list" and child.get("name") == "visibility":
                    vis_list = child
                    break
            if vis_list is None:
                continue
            for item in vis_list:
                if (item.tag != "label" or
                        not _is_allowed_mujoco_visibility(
                            item.get("value", ""))):
                    exposed.append(label)
                    break
        if seen != expected:
            missing = sorted(expected - seen)
            raise RuntimeError(
                f"bazel query --output=xml did not return all MuJoCo "
                f"targets (missing: {missing})")
        return sorted(exposed)

    def public_targets(self, targets):
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        return sorted(self.query(
            f'attr(visibility, "//visibility:public|//:__subpackages__", '
            f'{expr})',
            allow_external_exit_3=False))

    def visible_to(self, target_label, targets):
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        return sorted(self.query(
            f"visible({target_label}, {expr})",
            allow_external_exit_3=False))

    def members(self, target_set):
        return self.query(render(target_set))

    def somepath(self, frm, to):
        return self.query(f"somepath({render(frm)}, {render(to)})")

    def direct(self, frm, to):
        source = render(frm)
        return self.query(f"(deps({source}, 1) except ({source})) "
                          f"intersect ({render(to)})")


def _is_allowed_mujoco_visibility(vis_label):
    """True only for `//visibility:private` or package/subpackage visibility
    strictly within `//talOS/simulation/mujoco/...`."""
    if vis_label == "//visibility:private":
        return True
    if not vis_label.startswith("//talOS/simulation/mujoco"):
        return False
    pkg, sep, name = vis_label.partition(":")
    if not sep or name not in ("__pkg__", "__subpackages__"):
        return False
    return (pkg == "//talOS/simulation/mujoco" or
            pkg.startswith("//talOS/simulation/mujoco/"))


def _is_ascii_digit(ch):
    return "0" <= ch <= "9"


def _is_ident_char(ch):
    return ch.isalnum() or ch == "_"


def _strip_cpp_comments(text):
    """Splices C++ line continuations and strips comments, preserving line numbers.

    Returns `(with_strings, no_strings, line_map, errors)`:
    - `with_strings`: comment-stripped source with normal string literals kept
      (used to parse `#include "..."` directives);
    - `no_strings`: same length, with string/char literal bodies blanked to
      spaces (used to find forbidden identifier references);
    - `line_map`: 1-based original line number for every character;
    - `errors`: list of `(line, kind, detail)` for fail-closed lex errors
      (unterminated block comment or raw string).
    """
    # Normalize CRLF and bare CR line terminators (GCC and Clang treat bare
    # '\r' as a newline, ending `//` comments and starting `#include` lines).
    text = text.replace("\r\n", "\n").replace("\r", "\n")
    n = len(text)
    line_of = [0] * (n + 1)
    lineno = 1
    for idx, ch in enumerate(text):
        line_of[idx] = lineno
        if ch == "\n":
            lineno += 1
    line_of[n] = lineno

    def peek(pos):
        """Returns `(ch, next_pos, char_pos)` after C++ phase-2 splicing of
        backslash-newline continuations (including optional trailing horizontal
        whitespace). Not used inside raw string bodies, where C++11+ reverts
        phase-2 splicing."""
        while pos < n and text[pos] == "\\":
            j = pos + 1
            while j < n and text[j] in (" ", "\t", "\v", "\f"):
                j += 1
            if j < n and text[j] == "\n":
                pos = j + 1
                continue
            break
        if pos >= n:
            return "", n, n
        return text[pos], pos + 1, pos

    with_strings = []
    no_strings = []
    line_map = []
    errors = []
    # Tracks whether the current output line is at beginning-of-line ("bol"),
    # inside a preprocessing directive ("directive"), or has non-directive
    # tokens ("code").
    line_state = "bol"

    def emit(ch_ws, ch_ns, ln):
        nonlocal line_state
        with_strings.append(ch_ws)
        no_strings.append(ch_ns)
        line_map.append(ln)
        if ch_ws == "\n":
            line_state = "bol"
        elif line_state == "bol" and ch_ws not in (" ", "\t", "\v", "\f"):
            line_state = "directive" if ch_ws == "#" else "code"

    def quoted_literal(start_pos, next_pos, quote, kind):
        """Emits the `quote`-delimited literal starting at `start_pos`,
        delimiters kept and interior blanked in `no_strings`, returning the
        index after it. Refuses `??/` inside it: phase-1 `??/` -> `\\` can
        escape the closing quote or splice lines under trigraph-enabling flags
        and desync the lexer."""
        emit(quote, quote, line_of[start_pos])
        lit_chars = []
        lit_positions = []
        pos = next_pos
        while True:
            c, nxt_pos, c_pos = peek(pos)
            if not c:
                pos = nxt_pos
                break
            if c == "\\":
                emit(c, " ", line_of[c_pos])
                lit_chars.append(c)
                lit_positions.append(c_pos)
                ec, nxt2, ec_pos = peek(nxt_pos)
                if ec and ec != "\n":
                    emit(ec, " ", line_of[ec_pos])
                    lit_chars.append(ec)
                    lit_positions.append(ec_pos)
                    pos = nxt2
                else:
                    pos = nxt_pos
                continue
            if c == quote:
                emit(quote, quote, line_of[c_pos])
                pos = nxt_pos
                break
            if c == "\n":
                emit("\n", "\n", line_of[c_pos])
                pos = nxt_pos
                break
            emit(c, " ", line_of[c_pos])
            lit_chars.append(c)
            lit_positions.append(c_pos)
            pos = nxt_pos
        lit_text = "".join(lit_chars)
        found = lit_text.find("??/")
        while found != -1:
            errors.append((
                line_of[lit_positions[found]],
                "trigraph",
                f"uses C++ trigraph `??/` in {kind} "
                "(can escape quotes or splice lines under -trigraphs)",
            ))
            found = lit_text.find("??/", found + 3)
        return pos

    pos = 0
    while True:
        ch, nxt_pos, ch_pos = peek(pos)
        if not ch:
            break
        nxt, nxt2_pos, nxt_char_pos = peek(nxt_pos)
        # Line comment: replace with space, leave '\n' intact.
        if ch == "/" and nxt == "/":
            emit(" ", " ", line_of[ch_pos])
            comment_chars = []
            comment_positions = []
            pos = nxt2_pos
            while True:
                c, c_nxt, c_pos = peek(pos)
                if not c or c == "\n":
                    pos = c_pos
                    break
                comment_chars.append(c)
                comment_positions.append(c_pos)
                pos = c_nxt
            comment_text = "".join(comment_chars)
            for tm in TRIGRAPH_RE.finditer(comment_text):
                errors.append((
                    line_of[comment_positions[tm.start()]],
                    "trigraph",
                    f"uses C++ trigraph `{tm.group(0)}` in comment "
                    f"(can splice lines or close comments under -trigraphs)",
                ))
            continue
        # Block comment: replace with a single space inside a directive or on a
        # single line, and with '\n' when it spans a newline outside a
        # directive (so `int x; /*\n*/ #include ...` starts a directive line as
        # GCC/Clang do, while `# /*\n*/ include ...` stays on one line).
        if ch == "/" and nxt == "*":
            comment_chars = []
            comment_positions = []
            saw_newline = False
            closed = False
            end_pos = nxt2_pos
            scan = nxt2_pos
            while True:
                c, c_nxt, c_pos = peek(scan)
                if not c:
                    break
                if c == "*":
                    c2, c2_nxt, _ = peek(c_nxt)
                    if c2 == "/":
                        closed = True
                        end_pos = c2_nxt
                        break
                if c == "\n":
                    saw_newline = True
                comment_chars.append(c)
                comment_positions.append(c_pos)
                scan = c_nxt
            if not closed:
                errors.append((line_of[ch_pos], "unterminated-comment",
                               "unterminated block comment"))
                break
            comment_text = "".join(comment_chars)
            for tm in TRIGRAPH_RE.finditer(comment_text):
                errors.append((
                    line_of[comment_positions[tm.start()]],
                    "trigraph",
                    f"uses C++ trigraph `{tm.group(0)}` in comment "
                    f"(can splice lines or close comments under -trigraphs)",
                ))
            if saw_newline and line_state != "directive":
                emit("\n", "\n", line_of[end_pos])
            else:
                emit(" ", " ", line_of[ch_pos])
            pos = end_pos
            continue
        # Digraph `%:` at beginning of line starts a preprocessing directive.
        if line_state == "bol" and ch == "%" and nxt == ":":
            emit("%", "%", line_of[ch_pos])
            emit(":", ":", line_of[nxt_char_pos])
            line_state = "directive"
            pos = nxt2_pos
            continue
        # Identifier, or raw string literal: [u8|u|U|L]R"delim(...)delim".
        if ch == "_" or ch.isalpha():
            ident_chars = [ch]
            ident_positions = [ch_pos]
            scan = nxt_pos
            while True:
                c, c_nxt, c_pos = peek(scan)
                if c and _is_ident_char(c):
                    ident_chars.append(c)
                    ident_positions.append(c_pos)
                    scan = c_nxt
                else:
                    break
            ident = "".join(ident_chars)
            q_ch, _, q_pos = peek(scan)
            if ident in ("R", "u8R", "uR", "UR", "LR") and q_ch == '"':
                # C++11+ [lex.phases]: revert phase-2 line splicing inside raw
                # string delimiters and bodies by scanning raw `text`.
                paren = text.find("(", q_pos + 1)
                delim = text[q_pos + 1:paren] if paren != -1 else ""
                if (paren == -1 or len(delim) > 16 or
                        any(c in (" ", "\t", "\v", "\f", "\r", "\n", "\\", ")")
                            for c in delim)):
                    errors.append((line_of[ch_pos], "unterminated-string",
                                   "malformed raw string literal"))
                    break
                for tm in TRIGRAPH_RE.finditer(delim):
                    errors.append((
                        line_of[q_pos + 1 + tm.start()],
                        "trigraph",
                        f"uses C++ trigraph `{tm.group(0)}` in raw string "
                        f"delimiter",
                    ))
                closing = ")" + delim + '"'
                end = text.find(closing, paren + 1)
                if end == -1:
                    errors.append((line_of[ch_pos], "unterminated-string",
                                   "unterminated raw string literal"))
                    break
                stop = end + len(closing)
                for k in range(ch_pos, stop):
                    c = "\n" if text[k] == "\n" else " "
                    emit(c, c, line_of[k])
                line_state = "code"
                pos = stop
                continue
            for c, c_pos in zip(ident_chars, ident_positions):
                emit(c, c, line_of[c_pos])
            pos = scan
            continue
        # pp-number (C++14+ [lex.ppnumber]): starts with an ASCII digit or
        # '.' followed by an ASCII digit. Only here is '\'' a digit separator,
        # so tokens like `case'"':` or `return'"';` still lex `'"'` as a char
        # literal rather than opening a fake string.
        if _is_ascii_digit(ch) or (ch == "." and _is_ascii_digit(nxt)):
            if ch == ".":
                emit(ch, ch, line_of[ch_pos])
                emit(nxt, nxt, line_of[nxt_char_pos])
                pos = nxt2_pos
            else:
                emit(ch, ch, line_of[ch_pos])
                pos = nxt_pos
            while True:
                c, c_nxt, c_pos = peek(pos)
                if not c:
                    pos = c_nxt
                    break
                c_next, c_nxt2, c_next_pos = peek(c_nxt)
                if c == "'" and c_next and _is_ident_char(c_next):
                    emit(c, c, line_of[c_pos])
                    emit(c_next, c_next, line_of[c_next_pos])
                    pos = c_nxt2
                    continue
                if c in ("e", "E", "p", "P") and c_next in ("+", "-"):
                    emit(c, c, line_of[c_pos])
                    emit(c_next, c_next, line_of[c_next_pos])
                    pos = c_nxt2
                    continue
                if _is_ident_char(c) or c == ".":
                    emit(c, c, line_of[c_pos])
                    pos = c_nxt
                    continue
                break
            continue
        # Normal string literal: preserve in `with_strings` (for #include),
        # blank interior in `no_strings`. Character literal likewise
        # (pp-number digit separators were already consumed).
        if ch == '"':
            pos = quoted_literal(ch_pos, nxt_pos, '"', "string literal")
            continue
        if ch == "'":
            pos = quoted_literal(ch_pos, nxt_pos, "'", "character literal")
            continue
        emit(ch, ch, line_of[ch_pos])
        pos = nxt_pos

    return "".join(with_strings), "".join(no_strings), line_map, errors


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
        # MuJoCo gateway plugin package (game.h, world_rules.h, and in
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


def scan_cpp_text(path, text, *, mujoco_plugin=False, is_test_cpp=False,
                  exempt_cli=None):
    """Returns a list of SourceViolation found in one C++ source/header."""
    # GCC and Clang accept a leading UTF-8 BOM before line-1 directives.
    text = text.removeprefix("\ufeff")
    violations = []
    with_strings, no_strings, line_map, errors = _strip_cpp_comments(text)
    for lineno, kind, detail in errors:
        violations.append(SourceViolation(path, lineno, kind, detail))

    # Check every logical line for #include / #include_next directives.
    # Split only on '\n' (not str.splitlines(), which splits on \v and \f —
    # horizontal whitespace in GCC/Clang preprocessor directives).
    offset = 0
    total_len = len(with_strings)
    while offset < total_len:
        nl = with_strings.find("\n", offset)
        end = total_len if nl == -1 else nl + 1
        line_text = with_strings[offset:end].rstrip("\r\n")
        m = INCLUDE_DIRECTIVE_RE.match(line_text)
        if m:
            lineno = line_map[offset + m.start()] if line_map else 1
            directive = m.group(1)
            rest = m.group(2).strip(" \t\v\f")
            hm = HEADER_NAME_RE.match(rest)
            if not hm:
                violations.append(SourceViolation(
                    path, lineno, "computed-include",
                    f"#{directive} {rest or '<empty>'} (computed #include "
                    f"cannot be verified statically)"))
            else:
                raw_header = hm.group(1) if hm.group(1) is not None else hm.group(2)
                norm = _normalize_include(raw_header)
                if _is_forbidden_include(norm, mujoco_plugin=mujoco_plugin,
                                         is_test_cpp=is_test_cpp):
                    violations.append(SourceViolation(
                        path, lineno, "forbidden-include",
                        f"#{directive} \"{raw_header}\" (normalized: {norm})",
                        header=norm))
                elif _is_non_cpp_include(norm):
                    violations.append(SourceViolation(
                        path, lineno, "non-cpp-include",
                        f"#{directive} \"{raw_header}\" (non-C++ filename "
                        f"cannot be included; bypasses source discovery)"))
        offset = end

    # Check non-comment, non-string code for forbidden internal symbols.
    for symbol, pattern in FORBIDDEN_SYMBOLS:
        for m in pattern.finditer(no_strings):
            lineno = line_map[m.start()] if line_map else 1
            violations.append(SourceViolation(
                path, lineno, "forbidden-symbol",
                f"references forbidden framework internal `{symbol}`"))

    # Check non-test, non-CLI robot code for RULES.md 1 & 8 symbols.
    in_cli = (path in NON_NODE_CLI_FILES) if exempt_cli is None else bool(
        exempt_cli)
    if not _is_test_or_fixture_path(path) and not in_cli:
        for _, pattern, kind, detail, rule in ROBOT_SAFETY_CPP_SYMBOLS:
            for m in pattern.finditer(no_strings):
                lineno = line_map[m.start()] if line_map else 1
                violations.append(SourceViolation(
                    path, lineno, kind, detail, rule=rule))

    # Refuse preprocessor token pasting (## and %:%:) outside comments and
    # strings so macros cannot assemble NodeAccess/HardwareAccess identifiers.
    for m in TOKEN_PASTE_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "token-paste",
            f"uses preprocessor token pasting `{m.group(0)}` (can assemble "
            f"forbidden framework internals)"))

    # Refuse C++ trigraphs in code (comments and `??/` in literals were
    # checked in `_strip_cpp_comments`).
    for m in TRIGRAPH_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "trigraph",
            f"uses C++ trigraph `{m.group(0)}` (can assemble directives, "
            f"token pasting, or line splices under -trigraphs)"))

    # Refuse C++ Universal Character Names (\uXXXX / \UXXXXXXXX) outside
    # comments and string/char literals, where they can spell forbidden
    # identifiers such as `Node\u0041ccess`.
    for m in UCN_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "ucn-identifier",
            f"uses C++ universal character name `{m.group(0)}` in code "
            f"(can spell forbidden framework internals)"))

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def _is_in_scanned_tree(path):
    """True when `path` is under bench/, examples/, tools/scaffold_testdata/,
    or another robot tree outside talOS/ and repo tooling."""
    if path.startswith(SCANNED_SOURCE_ROOTS):
        return True
    if path.startswith(EXCLUDED_SOURCE_PREFIXES):
        return False
    return True


def _glob_to_regex(pattern):
    """Compiles a Bazel glob pattern (`*`, `**`, `?`) to a regex."""
    parts = ["^"]
    i = 0
    n = len(pattern)
    while i < n:
        if pattern[i:i + 3] == "**/":
            parts.append("(?:.*/)?")
            i += 3
        elif pattern[i:i + 2] == "**":
            parts.append(".*")
            i += 2
        elif pattern[i] == "*":
            parts.append("[^/]*")
            i += 1
        elif pattern[i] == "?":
            parts.append("[^/]")
            i += 1
        else:
            parts.append(re.escape(pattern[i]))
            i += 1
    parts.append("$")
    return re.compile("".join(parts))


def _resolve_build_label(pkg, raw):
    """Resolves a Bazel file label or package-relative path to a repo path."""
    if not raw or raw.startswith("@"):
        return None
    if raw.startswith("//"):
        body = raw[2:]
        if ":" in body:
            target_pkg, name = body.split(":", 1)
            candidate = f"{target_pkg}/{name}" if target_pkg else name
        else:
            candidate = body
    else:
        rel = raw[1:] if raw.startswith(":") else raw
        candidate = posixpath.join(pkg, rel) if pkg else rel
    norm = posixpath.normpath(candidate)
    if norm in ("", ".") or norm.startswith("../"):
        return None
    return norm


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


# Starlark methods that cannot mutate their receiver container. Any other
# attribute/method access (including `append`, `extend`, `insert`, `pop`,
# `popitem`, `remove`, `clear`, `update`, `setdefault`, or an unknown method)
# marks the receiver variable as mutated (fail closed).
_STARLARK_READONLY_METHODS = frozenset({
    "get",
    "keys",
    "values",
    "items",
    "copy",
    "index",
    "count",
    "elems",
    # Immutable string methods.
    "capitalize",
    "codepoints",
    "endswith",
    "find",
    "format",
    "isalnum",
    "isalpha",
    "isdigit",
    "islower",
    "isspace",
    "istitle",
    "isupper",
    "join",
    "lower",
    "lstrip",
    "partition",
    "removeprefix",
    "removesuffix",
    "replace",
    "rfind",
    "rpartition",
    "rsplit",
    "rstrip",
    "split",
    "splitlines",
    "startswith",
    "strip",
    "title",
    "upper",
})
# Methods safe on a `.bzl` macro's `**kwargs` pass-through parameter: read-only
# methods plus `pop` (which only removes a key and can never add `includes`).
_STARLARK_KWARG_PASSTHROUGH_METHODS = _STARLARK_READONLY_METHODS | frozenset({
    "pop",
})
# Built-in functions that do not mutate list/dict arguments passed to them
# (`getattr` is intentionally excluded: `getattr(obj, "append")` returns a
# mutating bound method).
_STARLARK_READONLY_BUILTINS = frozenset({
    "all",
    "any",
    "bool",
    "dict",
    "dir",
    "enumerate",
    "hasattr",
    "hash",
    "len",
    "list",
    "max",
    "min",
    "repr",
    "reversed",
    "set",
    "sorted",
    "str",
    "tuple",
    "type",
    "zip",
})
# Standard Bazel rules that cannot mutate Starlark list/dict containers passed
# to them via keyword or `**kwargs` arguments (when unshadowed or loaded from
# a standard Bazel ruleset).
_STARLARK_NON_MUTATING_RULES = frozenset({
    "alias",
    "cc_binary",
    "cc_import",
    "cc_library",
    "cc_proto_library",
    "cc_shared_library",
    "cc_test",
    "config_setting",
    "exports_files",
    "filegroup",
    "genrule",
    "glob",
    "package",
    "package_group",
    "platform",
    "py_binary",
    "py_library",
    "py_runtime",
    "py_test",
    "select",
    "sh_binary",
    "sh_library",
    "sh_test",
    "test_suite",
})
_STANDARD_BAZEL_RULE_LOAD_PREFIXES = (
    "@rules_cc//",
    "@rules_python//",
    "@rules_shell//",
    "@bazel_tools//",
)


def _container_root_names(node, skip_popped=False):
    """Yields every variable name referenced by `node` (fail closed).

    When `skip_popped=True`, omits the receiver of `.pop(...)` because the
    returned value has been detached from that container (arguments to `.pop`
    such as its default value are still traversed, and shallow copies such as
    `list(...)`, `dict(...)`, and `.copy()` still alias nested elements and
    are never skipped).
    """
    if isinstance(node, ast.Name):
        yield node.id
        return
    if (skip_popped and isinstance(node, ast.Call) and
            isinstance(node.func, ast.Attribute) and node.func.attr == "pop"):
        for a in node.args:
            yield from _container_root_names(a, skip_popped=skip_popped)
        for kw in node.keywords:
            yield from _container_root_names(kw.value, skip_popped=skip_popped)
        return
    for child in ast.iter_child_nodes(node):
        yield from _container_root_names(child, skip_popped=skip_popped)


def _iter_assigned_names(target):
    if isinstance(target, ast.Name):
        yield target.id
    elif isinstance(target, (ast.Tuple, ast.List)):
        for elt in target.elts:
            yield from _iter_assigned_names(elt)
    elif isinstance(target, ast.Starred):
        yield from _iter_assigned_names(target.value)


def _collect_shadowed_names(tree):
    """Returns `(shadowed_builtins, shadowed_rules)` for names bound or loaded
    from non-standard modules anywhere in `tree`."""
    assigned_or_param = set()
    shadowed_builtins = set()
    shadowed_rules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                assigned_or_param.update(_iter_assigned_names(target))
        elif isinstance(node, (ast.AugAssign, ast.AnnAssign, ast.NamedExpr,
                               ast.For, ast.comprehension)):
            assigned_or_param.update(_iter_assigned_names(node.target))
        elif isinstance(node, ast.FunctionDef):
            assigned_or_param.add(node.name)
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                assigned_or_param.add(arg.arg)
            if node.args.vararg:
                assigned_or_param.add(node.args.vararg.arg)
            if node.args.kwarg:
                assigned_or_param.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Lambda):
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                assigned_or_param.add(arg.arg)
            if node.args.vararg:
                assigned_or_param.add(node.args.vararg.arg)
            if node.args.kwarg:
                assigned_or_param.add(node.args.kwarg.arg)
        elif (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
              node.func.id == "load"):
            mod = (node.args[0].value
                   if (node.args and isinstance(node.args[0], ast.Constant) and
                       isinstance(node.args[0].value, str))
                   else None)
            is_std_rule_mod = (
                mod is not None and
                mod.startswith(_STANDARD_BAZEL_RULE_LOAD_PREFIXES))
            for a in node.args[1:]:
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    shadowed_builtins.add(a.value)
                    if not (is_std_rule_mod and
                            a.value in _STARLARK_NON_MUTATING_RULES):
                        shadowed_rules.add(a.value)
            for kw in node.keywords:
                if kw.arg:
                    shadowed_builtins.add(kw.arg)
                    orig = (kw.value.value
                            if (isinstance(kw.value, ast.Constant) and
                                isinstance(kw.value.value, str))
                            else None)
                    if not (is_std_rule_mod and
                            orig in _STARLARK_NON_MUTATING_RULES and
                            kw.arg in _STARLARK_NON_MUTATING_RULES):
                        shadowed_rules.add(kw.arg)
    shadowed_builtins |= assigned_or_param
    shadowed_rules |= assigned_or_param
    return frozenset(shadowed_builtins), frozenset(shadowed_rules)


def _is_ro_builtin_call(node, shadowed_builtins):
    if not (isinstance(node.func, ast.Name) and
            node.func.id in _STARLARK_READONLY_BUILTINS and
            node.func.id not in shadowed_builtins):
        return False
    # `sorted`/`max`/`min` can invoke a caller-supplied `key` callback that
    # mutates container elements in place.
    if (node.func.id in ("sorted", "max", "min") and
            any(kw.arg in ("key", None) for kw in node.keywords)):
        return False
    return True


def _is_non_mutating_bazel_rule_call(node, shadowed_builtins, shadowed_rules):
    if (isinstance(node.func, ast.Attribute) and
            isinstance(node.func.value, ast.Name) and
            node.func.value.id == "native" and
            "native" not in shadowed_builtins):
        return True
    if (isinstance(node.func, ast.Name) and
            node.func.id in _STARLARK_NON_MUTATING_RULES and
            node.func.id not in shadowed_rules):
        return True
    return False


def _record_target_mutations(target, assign_counts, mutated,
                             count_simple_name=False):
    if isinstance(target, ast.Name):
        if count_simple_name:
            assign_counts[target.id] = assign_counts.get(target.id, 0) + 1
        else:
            mutated.add(target.id)
    elif isinstance(target, (ast.Subscript, ast.Attribute)):
        mutated.update(_container_root_names(target.value))
    elif isinstance(target, (ast.Tuple, ast.List)):
        for elt in target.elts:
            _record_target_mutations(elt, assign_counts, mutated,
                                     count_simple_name=False)
    elif isinstance(target, ast.Starred):
        _record_target_mutations(target.value, assign_counts, mutated,
                                 count_simple_name=False)


def _propagate_aliases(mutated, alias_refs):
    changed = True
    while changed:
        changed = False
        for name in list(mutated):
            for ref in alias_refs.get(name, ()):
                if ref not in mutated:
                    mutated.add(ref)
                    changed = True


def _collect_starlark_bindings(tree, *, container_safe=False,
                               shadowed_names=None):
    """Returns single-assigned, unmutated top-level Starlark bindings.

    Any variable reassigned more than once, targeted by `AugAssign`,
    subscript/attribute assignment, loop/parameter binding, or a non-read-only
    method/attribute access (including through aliases when
    `container_safe=True`) is excluded (fail closed). With
    `container_safe=True`, variables passed to any call (including via
    `Call.func`, positional args, or keyword/splat args — exempting only
    `includes = ...` and `**var` on known non-mutating native/standard Bazel
    rules) are also excluded so helper calls cannot mutate containers in place.
    """
    if shadowed_names is None:
        shadowed_builtins, shadowed_rules = _collect_shadowed_names(tree)
    else:
        shadowed_builtins, shadowed_rules = shadowed_names

    top_level = {}
    for stmt in tree.body:
        if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
                isinstance(stmt.targets[0], ast.Name)):
            top_level[stmt.targets[0].id] = stmt.value

    assign_counts = {}
    mutated = set()
    def_names = set()
    alias_refs = {}

    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            simple = len(node.targets) == 1
            for target in node.targets:
                _record_target_mutations(target, assign_counts, mutated,
                                         count_simple_name=simple)
                for name in _iter_assigned_names(target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.AugAssign):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
        elif isinstance(node, ast.AnnAssign):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            if node.value is not None:
                for name in _iter_assigned_names(node.target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.NamedExpr):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.Delete):
            for target in node.targets:
                _record_target_mutations(target, assign_counts, mutated,
                                         count_simple_name=False)
        elif isinstance(node, (ast.For, ast.comprehension)):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.iter, skip_popped=True))
        elif isinstance(node, ast.FunctionDef):
            def_names.add(node.name)
            alias_refs.setdefault(node.name, set()).update(
                _container_root_names(node, skip_popped=True))
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                mutated.add(arg.arg)
            if node.args.vararg:
                mutated.add(node.args.vararg.arg)
            if node.args.kwarg:
                mutated.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Lambda):
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                mutated.add(arg.arg)
            if node.args.vararg:
                mutated.add(node.args.vararg.arg)
            if node.args.kwarg:
                mutated.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Attribute):
            if node.attr not in _STARLARK_READONLY_METHODS:
                mutated.update(_container_root_names(node.value))
        elif isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name) and node.func.id == "load":
                for a in node.args[1:]:
                    if isinstance(a, ast.Constant) and isinstance(a.value, str):
                        mutated.add(a.value)
                for kw in node.keywords:
                    if kw.arg:
                        mutated.add(kw.arg)
                continue
            if container_safe:
                is_ro_builtin = _is_ro_builtin_call(node, shadowed_builtins)
                is_ro_method = (
                    isinstance(node.func, ast.Attribute) and
                    node.func.attr in _STARLARK_READONLY_METHODS)
                is_non_mutating_rule = _is_non_mutating_bazel_rule_call(
                    node, shadowed_builtins, shadowed_rules)
                if not is_ro_builtin:
                    if not is_ro_method:
                        mutated.update(
                            _container_root_names(node.func, skip_popped=True))
                    for a in node.args:
                        mutated.update(
                            _container_root_names(a, skip_popped=True))
                    for kw in node.keywords:
                        if not (is_non_mutating_rule and
                                kw.arg in ("includes", None)):
                            mutated.update(
                                _container_root_names(
                                    kw.value, skip_popped=True))

    for name, count in assign_counts.items():
        if count > 1:
            mutated.add(name)

    if container_safe:
        _propagate_aliases(mutated, alias_refs)
    return {k: v for k, v in top_level.items()
            if k not in mutated and k not in def_names}


def _function_mutates_kwarg(func_node, kw_name, shadowed_builtins=frozenset(),
                            shadowed_rules=frozenset()):
    """True when `func_node`'s `**kw_name` parameter may be mutated, rebound,
    or forwarded to a non-builtin helper alongside another `**kw_name` call
    (or inside a loop/nested function) (fail closed)."""
    mutated = set()
    alias_refs = {}
    total_kw_splats = 0
    non_builtin_kw_splats = 0
    non_builtin_kw_splat_in_loop_or_nested = False

    def walk(node, in_loop_or_nested):
        nonlocal total_kw_splats, non_builtin_kw_splats
        nonlocal non_builtin_kw_splat_in_loop_or_nested
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    if target.id == kw_name:
                        mutated.add(kw_name)
                else:
                    _record_target_mutations(target, {}, mutated,
                                             count_simple_name=False)
                for name in _iter_assigned_names(target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.AugAssign):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
        elif isinstance(node, ast.AnnAssign):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            if node.value is not None:
                for name in _iter_assigned_names(node.target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.NamedExpr):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.Delete):
            for target in node.targets:
                _record_target_mutations(target, {}, mutated,
                                         count_simple_name=False)
        elif isinstance(node, (ast.For, ast.comprehension)):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.iter, skip_popped=True))
        elif isinstance(node, ast.FunctionDef):
            alias_refs.setdefault(node.name, set()).update(
                _container_root_names(node, skip_popped=True))
        elif isinstance(node, ast.Attribute):
            if node.attr not in _STARLARK_KWARG_PASSTHROUGH_METHODS:
                mutated.update(_container_root_names(node.value,
                                                     skip_popped=True))
        elif isinstance(node, ast.Call):
            is_ro_builtin = _is_ro_builtin_call(node, shadowed_builtins)
            is_safe_method = (
                isinstance(node.func, ast.Attribute) and
                node.func.attr in _STARLARK_KWARG_PASSTHROUGH_METHODS)
            is_non_mutating_rule = _is_non_mutating_bazel_rule_call(
                node, shadowed_builtins, shadowed_rules)
            if not is_ro_builtin:
                if not is_safe_method:
                    mutated.update(
                        _container_root_names(node.func, skip_popped=True))
                for a in node.args:
                    mutated.update(_container_root_names(a, skip_popped=True))
                for kw in node.keywords:
                    if (kw.arg is None and isinstance(kw.value, ast.Name) and
                            kw.value.id == kw_name):
                        total_kw_splats += 1
                        if not is_non_mutating_rule:
                            non_builtin_kw_splats += 1
                            if in_loop_or_nested:
                                non_builtin_kw_splat_in_loop_or_nested = True
                    else:
                        mutated.update(
                            _container_root_names(kw.value, skip_popped=True))

        child_in_loop_or_nested = in_loop_or_nested or isinstance(
            node, (ast.For, ast.While, ast.comprehension,
                   ast.Lambda, ast.FunctionDef))
        for child in ast.iter_child_nodes(node):
            walk(child, child_in_loop_or_nested)

    for stmt in func_node.body:
        walk(stmt, False)

    if non_builtin_kw_splat_in_loop_or_nested:
        mutated.add(kw_name)
    if non_builtin_kw_splats > 0 and total_kw_splats > 1:
        mutated.add(kw_name)

    _propagate_aliases(mutated, alias_refs)
    return kw_name in mutated


def _is_safe_starlark_kwargs_dict(node, safe_bindings, str_bindings,
                                  seen=frozenset()):
    """True only when `node` resolves to a literal Starlark dict whose keys
    are all statically known strings (or recursively safe unpacked dicts)
    and none sets a non-empty `includes`."""
    if isinstance(node, ast.Name):
        if node.id in safe_bindings and node.id not in seen:
            return _is_safe_starlark_kwargs_dict(
                safe_bindings[node.id], safe_bindings, str_bindings,
                seen | {node.id})
        return False
    if not isinstance(node, ast.Dict):
        return False
    for k, v in zip(node.keys, node.values):
        if k is None:
            if not _is_safe_starlark_kwargs_dict(
                    v, safe_bindings, str_bindings, seen):
                return False
            continue
        key_str = _eval_starlark_str(k, str_bindings)
        if key_str is None:
            return False
        if (key_str == "includes" and
                not _is_empty_starlark_includes(v, safe_bindings)):
            return False
    return True


def _eval_starlark_str_seq(node, bindings, seen=frozenset()):
    """Evaluates a Starlark list/tuple of constant strings (including variable
    references and `+` list/tuple concatenations)."""
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _eval_starlark_str_seq(
            bindings[node.id], bindings, seen | {node.id})
    if isinstance(node, (ast.List, ast.Tuple)):
        parts = []
        for elt in node.elts:
            val = _eval_starlark_str(elt, bindings, seen)
            if val is None:
                return None
            parts.append(val)
        return parts
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_starlark_str_seq(node.left, bindings, seen)
        right = _eval_starlark_str_seq(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
    return None


def _eval_starlark_str(node, bindings, seen=frozenset()):
    """Evaluates a Starlark string constant, constant `+` concat, `%` format,
    `.format(...)`, or `.join(...)`."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings:
        if node.id not in seen:
            return _eval_starlark_str(bindings[node.id], bindings,
                                      seen | {node.id})
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_starlark_str(node.left, bindings, seen)
        right = _eval_starlark_str(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod):
        fmt = _eval_starlark_str(node.left, bindings, seen)
        if fmt is None:
            return None
        rhs = node.right
        if isinstance(rhs, ast.Name) and rhs.id in bindings and rhs.id not in seen:
            rhs = bindings[rhs.id]
            seen = seen | {node.right.id}
        if isinstance(rhs, ast.Tuple):
            items = [_eval_starlark_str(e, bindings, seen) for e in rhs.elts]
            if any(v is None for v in items):
                return None
            arg = tuple(items)
        elif isinstance(rhs, ast.Dict):
            arg = {}
            for k, v in zip(rhs.keys, rhs.values):
                if k is None:
                    return None
                ks = _eval_starlark_str(k, bindings, seen)
                vs = _eval_starlark_str(v, bindings, seen)
                if ks is None or vs is None:
                    return None
                arg[ks] = vs
        else:
            arg = _eval_starlark_str(rhs, bindings, seen)
            if arg is None:
                return None
        try:
            return fmt % arg
        except (TypeError, ValueError, KeyError):
            return None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and
            node.func.attr == "format"):
        fmt = _eval_starlark_str(node.func.value, bindings, seen)
        if fmt is None:
            return None
        pos = []
        for a in node.args:
            val = _eval_starlark_str(a, bindings, seen)
            if val is None:
                return None
            pos.append(val)
        kw = {}
        for k in node.keywords:
            if k.arg is None:
                return None
            val = _eval_starlark_str(k.value, bindings, seen)
            if val is None:
                return None
            kw[k.arg] = val
        try:
            return fmt.format(*pos, **kw)
        except (ValueError, KeyError, IndexError):
            return None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and
            node.func.attr == "join" and len(node.args) == 1 and
            not node.keywords):
        sep = _eval_starlark_str(node.func.value, bindings, seen)
        if sep is None:
            return None
        parts = _eval_starlark_str_seq(node.args[0], bindings, seen)
        if parts is None:
            return None
        return sep.join(parts)
    return None


def _extract_starlark_header_candidates(value):
    """Yields header-path candidates embedded in a Starlark string."""
    s_slash = value.replace("\\", "/")
    for tok in STARLARK_PATH_TOKEN_RE.findall(s_slash):
        yield tok
        m = STARLARK_COPT_JOINED_RE.match(tok)
        if m:
            yield m.group(1)
        if ":" in tok:
            pkg, name = tok.rsplit(":", 1)
            if "." in name or "/" in name:
                yield f"{pkg}/{name}"


def _is_empty_starlark_includes(node, bindings, seen=frozenset()):
    """True only when a Starlark `includes` value is provably empty (`[]`, `()`,
    or `None`, directly or via top-level bindings)."""
    if isinstance(node, ast.Constant) and node.value is None:
        return True
    if isinstance(node, (ast.List, ast.Tuple)):
        return len(node.elts) == 0
    if (isinstance(node, ast.Name) and node.id in bindings and
            node.id not in seen):
        return _is_empty_starlark_includes(
            bindings[node.id], bindings, seen | {node.id})
    return False


def scan_starlark_ast(path, tree, *, mujoco_plugin=False):
    """Refuses BUILD / `.bzl` string constants carrying bypass symbols,
    token pasting, C++ trigraphs, forbidden header paths, or forbidden
    `-include`/`-imacros`/`-trigraphs`/`-ftrigraphs`/include-path compiler
    flags, as well as non-empty (or dynamic/mutated) `includes` keyword
    arguments and dynamic/mutated `**kwargs` splats."""
    shadowed_names = _collect_shadowed_names(tree)
    shadowed_builtins, shadowed_rules = shadowed_names
    bindings = _collect_starlark_bindings(tree, shadowed_names=shadowed_names)
    safe_bindings = _collect_starlark_bindings(
        tree, container_safe=True, shadowed_names=shadowed_names)
    violations = []
    seen_keys = set()
    reported_flag_nodes = set()

    def add(lineno, kind, detail, header=""):
        key = (lineno, kind, detail)
        if key not in seen_keys:
            seen_keys.add(key)
            violations.append(SourceViolation(path, lineno, kind, detail,
                                              header=header))

    # Refuse non-empty (or dynamic/mutated) `includes = ...` attributes and
    # non-literal/mutated `**kwargs` splats on rule/macro calls: Bazel
    # translates `includes` into `-isystem` search paths that can shorten
    # `#include` paths past static header checks. Unmodified `.bzl` macro
    # `**kwargs` pass-through stays allowed because call sites are checked.
    def check_calls(node, passthrough_kwargs):
        if isinstance(node, ast.FunctionDef):
            shadowed = {
                arg.arg
                for arg in (list(node.args.posonlyargs) +
                            list(node.args.args) +
                            list(node.args.kwonlyargs))
            }
            if node.args.vararg:
                shadowed.add(node.args.vararg.arg)
            if node.args.kwarg:
                shadowed.add(node.args.kwarg.arg)
            inner_kwargs = set(passthrough_kwargs) - shadowed
            if (node.args.kwarg and not _function_mutates_kwarg(
                    node, node.args.kwarg.arg,
                    shadowed_builtins, shadowed_rules)):
                inner_kwargs.add(node.args.kwarg.arg)
            for default in node.args.defaults:
                check_calls(default, passthrough_kwargs)
            for default in node.args.kw_defaults:
                if default is not None:
                    check_calls(default, passthrough_kwargs)
            for dec in node.decorator_list:
                check_calls(dec, passthrough_kwargs)
            inner_frozen = frozenset(inner_kwargs)
            for stmt in node.body:
                check_calls(stmt, inner_frozen)
            return
        if isinstance(node, ast.Lambda):
            shadowed = {
                arg.arg
                for arg in (list(node.args.posonlyargs) +
                            list(node.args.args) +
                            list(node.args.kwonlyargs))
            }
            if node.args.vararg:
                shadowed.add(node.args.vararg.arg)
            if node.args.kwarg:
                shadowed.add(node.args.kwarg.arg)
            for default in node.args.defaults:
                check_calls(default, passthrough_kwargs)
            for default in node.args.kw_defaults:
                if default is not None:
                    check_calls(default, passthrough_kwargs)
            check_calls(node.body, passthrough_kwargs - shadowed)
            return
        if isinstance(node, ast.Call):
            for kw in node.keywords:
                if kw.arg == "includes":
                    if not _is_empty_starlark_includes(kw.value, safe_bindings):
                        lineno = getattr(
                            kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` (adds -isystem "
                            "search paths that can shorten #include paths)")
                elif kw.arg is None:
                    if (isinstance(kw.value, ast.Name) and
                            kw.value.id in passthrough_kwargs):
                        continue
                    if not _is_safe_starlark_kwargs_dict(
                            kw.value, safe_bindings, bindings):
                        lineno = getattr(
                            kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` or uses "
                            "dynamic/mutated **kwargs (adds -isystem search "
                            "paths or cannot verify statically that `includes` "
                            "is unset)")
        for child in ast.iter_child_nodes(node):
            check_calls(child, passthrough_kwargs)

    check_calls(tree, frozenset())

    # First detect adjacent flag+arg list/tuple pairs like `["-include", "foo"]`.
    for node in ast.walk(tree):
        if isinstance(node, (ast.List, ast.Tuple)):
            elts = node.elts
            for idx in range(len(elts) - 1):
                flag = _eval_starlark_str(elts[idx], bindings)
                if flag in FORBIDDEN_COPT_ADJACENT_FLAGS:
                    arg = _eval_starlark_str(elts[idx + 1], bindings)
                    if arg is not None:
                        lineno = getattr(elts[idx], "lineno", 1)
                        add(lineno, "starlark-forbidden-copt",
                            f"Starlark list uses forbidden compiler flag "
                            f"`{flag}` with `{arg}`")
                        reported_flag_nodes.add(id(elts[idx]))

    # Inspect every string constant (and constant string concatenation/join).
    for node in ast.walk(tree):
        if not isinstance(node, (ast.Constant, ast.BinOp, ast.Call)):
            continue
        val = _eval_starlark_str(node, bindings)
        if val is None:
            continue
        lineno = getattr(node, "lineno", 1)

        for symbol, pattern in FORBIDDEN_SYMBOLS:
            if pattern.search(val):
                add(lineno, "starlark-forbidden-symbol",
                    f"Starlark string references forbidden framework internal "
                    f"`{symbol}`")

        for m in TOKEN_PASTE_RE.finditer(val):
            add(lineno, "starlark-token-paste",
                f"Starlark string uses preprocessor token pasting "
                f"`{m.group(0)}` (can assemble forbidden framework internals)")

        for m in TRIGRAPH_RE.finditer(val):
            add(lineno, "starlark-trigraph",
                f"Starlark string uses C++ trigraph `{m.group(0)}` (can "
                f"assemble token pasting or directives in compiler defines)")

        for m in UCN_RE.finditer(val):
            add(lineno, "starlark-ucn-identifier",
                f"Starlark string uses C++ universal character name "
                f"`{m.group(0)}` (can spell forbidden framework internals in "
                f"compiler defines)")

        if id(node) not in reported_flag_nodes:
            for tok in re.findall(r"[^\s,]+", val):
                if FORBIDDEN_COPT_FLAG_RE.match(tok):
                    add(lineno, "starlark-forbidden-copt",
                        f"Starlark string uses forbidden compiler flag `{tok}`")

        for cand in _extract_starlark_header_candidates(val):
            norm = _normalize_include(cand)
            if _is_forbidden_include(norm, starlark=True,
                                     mujoco_plugin=mujoco_plugin):
                add(lineno, "starlark-forbidden-include",
                    f"Starlark string references forbidden header `{norm}`",
                    header=norm)

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def _extract_build_referenced_files(build_path, tree, tracked_set, pkg_files):
    """Extracts tracked files referenced in BUILD `hdrs` or `textual_hdrs`
    (expanding same-package `filegroup`s), so even a file whose suffix is on
    `NON_CPP_SUFFIXES` is scanned as C++ if explicitly included as a header."""
    pkg = os.path.dirname(build_path)
    bindings = _collect_starlark_bindings(tree)

    def extract_strings(node, seen=frozenset()):
        val = _eval_starlark_str(node, bindings, seen)
        if val is not None:
            yield val
            return
        if isinstance(node, ast.Name) and node.id in bindings:
            if node.id not in seen:
                yield from extract_strings(bindings[node.id], seen | {node.id})
            return
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "glob"):
            inc_patterns = []
            exc_patterns = []
            if node.args:
                inc_patterns.extend(extract_strings(node.args[0], seen))
            for kw in node.keywords:
                if kw.arg == "include":
                    inc_patterns.extend(extract_strings(kw.value, seen))
                elif kw.arg == "exclude":
                    exc_patterns.extend(extract_strings(kw.value, seen))
            inc_res = [_glob_to_regex(p) for p in inc_patterns]
            exc_res = [_glob_to_regex(p) for p in exc_patterns]
            for rel in pkg_files:
                if (any(r.match(rel) for r in inc_res) and
                        not any(r.match(rel) for r in exc_res)):
                    yield rel
            return
        for child in ast.iter_child_nodes(node):
            yield from extract_strings(child, seen)

    # Index same-package filegroups so `textual_hdrs = [":fg"]` expands `fg`.
    filegroups = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "filegroup"):
            fg_name = None
            fg_srcs = []
            for kw in node.keywords:
                if kw.arg == "name":
                    fg_name = _eval_starlark_str(kw.value, bindings)
                elif kw.arg == "srcs":
                    fg_srcs.extend(extract_strings(kw.value))
            if fg_name:
                filegroups[fg_name] = fg_srcs

    def resolve_with_filegroups(raw, seen_fg=frozenset()):
        candidate = _resolve_build_label(pkg, raw)
        if not candidate:
            return
        if candidate in tracked_set:
            yield candidate
            return
        # Check same-package filegroup target name (`:fg`, `fg`, `//pkg:fg`).
        fg_key = None
        if raw.startswith(":"):
            fg_key = raw[1:]
        elif raw.startswith("//"):
            body = raw[2:]
            if ":" in body:
                target_pkg, target_name = body.split(":", 1)
                if target_pkg == pkg:
                    fg_key = target_name
        elif "/" not in raw:
            fg_key = raw
        if fg_key and fg_key in filegroups and fg_key not in seen_fg:
            for src in filegroups[fg_key]:
                yield from resolve_with_filegroups(src, seen_fg | {fg_key})

    found = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        for kw in node.keywords:
            if kw.arg not in ("hdrs", "textual_hdrs"):
                continue
            for raw in extract_strings(kw.value):
                for candidate in resolve_with_filegroups(raw):
                    if not _is_in_scanned_tree(candidate):
                        continue
                    if _is_starlark_file(candidate):
                        continue
                    found.add(candidate)
    return found


# The MuJoCo dependency (docs/METHODOLOGY.md §13): only packages under
# MUJOCO_PACKAGE may name `@mujoco`, so no node and not the RoboRIO program
# links it. Every tracked BUILD, BUILD.bazel and `.bzl` file elsewhere is
# scanned, talOS/ and tools/ included.
MUJOCO_PACKAGE = "talOS/simulation/mujoco/"
MUJOCO_LABEL_RE = re.compile(
    r"^@{1,2}(?:[^/@:]*[+~])?mujoco(?:[+~][^/:]*)?(?://|:|$)")
MUJOCO_LOAD_RE = re.compile(
    r"^(?:@{1,2}(?:(?:talos|_main)(?:[+~][^/]*)?)?)?"
    r"//talOS/simulation/mujoco(?:[/:]|$)")


def _statement_context(stmt):
    """Names the top-level statement a finding sits in: a rule or macro call
    with its `name`, a `def`, or an assignment."""
    if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
        call = stmt.value
        kind = call.func.id if isinstance(call.func, ast.Name) else "call"
        for kw in call.keywords:
            if kw.arg == "name" and isinstance(kw.value, ast.Constant):
                return f'{kind}(name = "{kw.value.value}")'
        return kind
    if isinstance(stmt, ast.FunctionDef):
        return f"def {stmt.name}"
    if isinstance(stmt, ast.Assign) and isinstance(stmt.targets[0], ast.Name):
        return f"{stmt.targets[0].id} = ..."
    return "top level"


def _is_module_bazel_file(path):
    base = os.path.basename(path)
    return base == "MODULE.bazel" or base.endswith(".MODULE.bazel")


def _scan_module_bazel(path, tree):
    """Refuses a `repo_name` alias or dynamic `bazel_dep` / `use_repo` alias
    for `mujoco` in any `MODULE.bazel` or `*.MODULE.bazel` file."""
    bindings = _collect_starlark_bindings(tree)
    found = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func_id = getattr(node.func, "id", "")
        if func_id == "bazel_dep":
            if (any(k.arg is None for k in node.keywords) or
                    any(isinstance(a, ast.Starred) for a in node.args)):
                found.setdefault(
                    node.lineno,
                    "bazel_dep uses *args or **kwargs splat; cannot verify "
                    "statically that mujoco has no repo_name alias "
                    "(fail closed)")
                continue
            kw = {k.arg: k.value for k in node.keywords}
            name_node = kw.get("name", node.args[0] if node.args else None)
            repo_node = kw.get(
                "repo_name", node.args[3] if len(node.args) > 3 else None)
            if repo_node is None:
                continue
            name_val = (
                _eval_starlark_str(name_node, bindings)
                if name_node is not None else None)
            repo_val = _eval_starlark_str(repo_node, bindings)
            if name_val is None or (name_val == "mujoco" and
                                    repo_val != "mujoco"):
                found.setdefault(
                    node.lineno,
                    "mujoco's bazel_dep sets a repo_name (or dynamic name); "
                    "the @mujoco check would not see its labels")
        elif func_id == "use_repo":
            if any(isinstance(a, ast.Starred) for a in node.args):
                found.setdefault(
                    node.lineno,
                    "use_repo uses *args splat; cannot verify statically "
                    "that mujoco is not aliased (fail closed)")
                continue
            for k in node.keywords:
                if k.arg is None:
                    found.setdefault(
                        node.lineno,
                        "use_repo uses **kwargs splat; cannot verify "
                        "statically that mujoco is not aliased (fail closed)")
                    continue
                val = _eval_starlark_str(k.value, bindings)
                if val is None:
                    found.setdefault(
                        node.lineno,
                        f"use_repo keyword `{k.arg}` has non-static value; "
                        f"cannot verify statically that mujoco is not aliased "
                        f"(fail closed)")
                elif val == "mujoco" and k.arg != "mujoco":
                    found.setdefault(
                        node.lineno,
                        f"use_repo aliases `mujoco` as `{k.arg}`; the "
                        f"@mujoco check would not see its labels")
    return sorted(found.items())


def scan_mujoco_labels(path, tree, *, allow_mujoco_dep=False):
    """Refuses a `@mujoco` label, or a load from `@mujoco` or the MuJoCo
    package, in a Starlark file outside MUJOCO_PACKAGE. When
    `allow_mujoco_dep` is True (verified standalone MuJoCo plugin BUILD files
    only), `@mujoco` dependency labels stay allowed while `load` from
    `@mujoco` or `//talOS/simulation/mujoco` remains refused. Returns
    `(line, detail)` pairs."""
    bindings = _collect_starlark_bindings(tree)
    found = {}
    for stmt in tree.body:
        context = _statement_context(stmt)
        for node in ast.walk(stmt):
            if (isinstance(node, ast.Call) and
                    isinstance(node.func, ast.Name) and
                    node.func.id == "load" and node.args):
                label = _eval_starlark_str(node.args[0], bindings)
                stripped = label.strip() if label is not None else None
                if (stripped is None or MUJOCO_LOAD_RE.match(stripped) or
                        MUJOCO_LABEL_RE.match(stripped)):
                    found.setdefault(getattr(node, "lineno", stmt.lineno), (
                        f"load from MuJoCo ({label}) outside "
                        f"{MUJOCO_PACKAGE}"))
                continue
            if allow_mujoco_dep:
                continue
            if not isinstance(node, (ast.Constant, ast.BinOp, ast.Call)):
                continue
            val = _eval_starlark_str(node, bindings)
            if val is not None and MUJOCO_LABEL_RE.match(val.strip()):
                found.setdefault(getattr(node, "lineno", stmt.lineno), (
                    f"{context} names `{val.strip()}`; only {MUJOCO_PACKAGE} "
                    f"may depend on MuJoCo"))
    return sorted(found.items())


_STANDALONE_MUJOCO_GATEWAY_BZL_RE = re.compile(
    r"^@{1,2}talos(?:\+[^/]*)?//talOS/build:mujoco\.bzl$")
_STANDALONE_NODE_RULE_NAMES = frozenset({
    "talos_cc_node",
    "talos_py_node",
    "talos_cc_shared_node",
})
_STANDALONE_PLUGIN_PRIVATE_CPP_KINDS = frozenset({
    "cc_library",
    "cc_import",
    "cc_shared_library",
    "objc_library",
    "alias",
})
_STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST = frozenset({
    "glob",
    "select",
    "Label",
})


def _standalone_plugin_rule_sources():
    """Allowed rule sources (native or approved external `.bzl`) in a verified
    standalone MuJoCo gateway plugin BUILD file."""
    return {
        "alias": (None,),
        "cc_binary": (None, "@rules_cc//cc:defs.bzl",
                      "@rules_cc//cc:cc_binary.bzl"),
        "cc_import": (None, "@rules_cc//cc:defs.bzl",
                      "@rules_cc//cc:cc_import.bzl"),
        "cc_library": (None, "@rules_cc//cc:defs.bzl",
                       "@rules_cc//cc:cc_library.bzl"),
        "cc_shared_library": (None, "@rules_cc//cc:defs.bzl",
                              "@rules_cc//cc:cc_shared_library.bzl"),
        "cc_test": (None, "@rules_cc//cc:defs.bzl",
                    "@rules_cc//cc:cc_test.bzl"),
        "config_setting": (None,),
        "constraint_value": (None, "@platforms//os:os.bzl",
                             "@platforms//cpu:cpu.bzl"),
        "copy_to_bin": ("@aspect_bazel_lib//lib:copy_to_bin.bzl",),
        "exports_files": (None,),
        "filegroup": (None,),
        "genrule": (None,),
        "objc_library": (None, "@rules_cc//cc:defs.bzl",
                         "@rules_cc//cc:objc_library.bzl"),
        "package": (None,),
        "platform": (None,),
        "py_binary": (None, "@rules_python//python:defs.bzl",
                      "@rules_python//python:py_binary.bzl"),
        "py_library": (None, "@rules_python//python:defs.bzl",
                       "@rules_python//python:py_library.bzl"),
        "py_test": (None, "@rules_python//python:defs.bzl",
                    "@rules_python//python:py_test.bzl"),
        "robot_model_sync_test": ("@talos//talOS/build:robot_model.bzl",),
        "sh_binary": (None, "@rules_shell//shell:sh_binary.bzl"),
        "sh_test": (None, "@rules_shell//shell:sh_test.bzl"),
        "talos_mujoco_gateway": ("@talos//talOS/build:mujoco.bzl",),
        "test_suite": (None,),
    }


def _normalize_external_bzl_source(label):
    """Normalizes Bzlmod `@@repo//...` to `@repo//...` for rule-source lookup."""
    if label.startswith("@@"):
        return "@" + label[2:]
    return label


def _is_package_private_visibility(vis, pkg):
    """True iff every visibility label in `vis` admits only package `pkg`
    (or nothing)."""
    if vis is None:
        return False
    pkg_self = f"//{pkg}:__pkg__" if pkg else "//:__pkg__"
    allowed = {"//visibility:private", ":__pkg__", pkg_self}
    return all(entry in allowed for entry in vis)


def _is_verified_standalone_mujoco_plugin_build(pkg, tree):
    """Fail-closed verifier for a standalone robot repo MuJoCo plugin package.

    Returns True ONLY when `tree` (the AST of `pkg`'s BUILD / BUILD.bazel):
    (a) loads `talos_mujoco_gateway` from `@talos//talOS/build:mujoco.bzl` and
        invokes it at top level,
    (b) loads/invokes no node rule (`talos_cc_node`, `talos_py_node`,
        `talos_cc_shared_node`) and no unverified `.bzl` macro or function, and
    (c) exports no C++ library or alias (`cc_library`, `cc_import`,
        `cc_shared_library`, `objc_library`, `alias`) outside `pkg` (refusing
        external `package(default_visibility = ...)` whenever any such rule
        lacks explicit package-private visibility, and refusing any explicit
        external or non-constant visibility on such a rule).
    """
    if any(isinstance(n, (ast.FunctionDef, ast.Lambda)) for n in ast.walk(tree)):
        return False
    allowed_sources = _standalone_plugin_rule_sources()
    bindings = _collect_starlark_bindings(tree, container_safe=True)
    top_level_calls = {
        stmt.value for stmt in tree.body
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)
    }

    loaded = {}  # local_name -> (raw_bzl_src, orig_symbol)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "load"):
            if node not in top_level_calls or not node.args:
                return False
            if (any(isinstance(a, ast.Starred) for a in node.args) or
                    any(k.arg is None for k in node.keywords)):
                return False
            bzl_src = _eval_starlark_str(node.args[0], bindings)
            if bzl_src is None:
                return False
            bzl_src = bzl_src.strip()
            norm_src = _normalize_external_bzl_source(bzl_src)
            entries = []
            for arg in node.args[1:]:
                sym = _eval_starlark_str(arg, bindings)
                if sym is None:
                    return False
                entries.append((sym, sym))
            for kw in node.keywords:
                sym = _eval_starlark_str(kw.value, bindings)
                if sym is None:
                    return False
                entries.append((kw.arg, sym))
            for local_name, orig_sym in entries:
                if (orig_sym in _STANDALONE_NODE_RULE_NAMES or
                        local_name in _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST or
                        local_name in ("load", "package", "native")):
                    return False
                if orig_sym == "talos_mujoco_gateway":
                    if not _STANDALONE_MUJOCO_GATEWAY_BZL_RE.match(bzl_src):
                        return False
                else:
                    if orig_sym not in allowed_sources:
                        return False
                    if norm_src not in allowed_sources[orig_sym]:
                        return False
                loaded[local_name] = (bzl_src, orig_sym)

    # Refuse shadowing any loaded symbol, recognized rule name, or nested
    # pure-expression builtin, and refuse aliasing rule/macro symbols on the
    # RHS of any assignment (`mk_lib = cc_library`, `pkg_cfg = package`).
    reserved = (set(loaded) | set(allowed_sources) |
                _STANDALONE_NODE_RULE_NAMES |
                _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST |
                {"load", "package", "native"})
    for node in ast.walk(tree):
        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
            if node.id in reserved:
                return False
        elif isinstance(node, ast.Assign):
            for val_node in ast.walk(node.value):
                if (isinstance(val_node, ast.Name) and
                        isinstance(val_node.ctx, ast.Load) and
                        val_node.id in reserved):
                    return False

    # Top-level statements may only be approved calls, simple assignments,
    # pass, or string docstrings (no top-level control flow hiding rules).
    for stmt in tree.body:
        if isinstance(stmt, (ast.Assign, ast.Pass)):
            continue
        if (isinstance(stmt, ast.Expr) and
                isinstance(stmt.value, ast.Constant) and
                isinstance(stmt.value.value, str)):
            continue
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
            continue
        return False

    default_visibility = ["//visibility:private"]
    saw_package = False
    has_gateway_call = False

    # Inspect EVERY call in the AST (fail closed):
    # - reject any attribute call (`native.cc_library`, `ALIAS.append`) or
    #   dynamic call (`funcs[0](...)`);
    # - top-level calls must be `load` or an approved rule from
    #   `allowed_sources`;
    # - non-top-level calls (inside rule args or assignments) must be in
    #   `_STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST` (`glob`, `select`, `Label`).
    for call in (n for n in ast.walk(tree) if isinstance(n, ast.Call)):
        if not isinstance(call.func, ast.Name):
            return False
        fname = call.func.id
        if call not in top_level_calls:
            if (fname in loaded or
                    fname not in _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST):
                return False
            continue
        if fname == "load":
            continue
        if fname in loaded:
            canonical = loaded[fname][1]
        else:
            canonical = fname
            if (canonical not in allowed_sources or
                    None not in allowed_sources[canonical]):
                return False
        if canonical in _STANDALONE_NODE_RULE_NAMES:
            return False
        if canonical == "package":
            if saw_package:
                return False
            if (any(isinstance(a, ast.Starred) for a in call.args) or
                    any(k.arg is None for k in call.keywords)):
                return False
            saw_package = True
            for kw in call.keywords:
                if kw.arg == "default_visibility":
                    dv = _eval_starlark_str_seq(kw.value, bindings)
                    if dv is None:
                        return False
                    default_visibility = dv
        elif canonical == "talos_mujoco_gateway":
            if fname in loaded:
                has_gateway_call = True

    if not has_gateway_call:
        return False

    for call in top_level_calls:
        fname = call.func.id
        if fname == "load":
            continue
        canonical = loaded[fname][1] if fname in loaded else fname
        if canonical not in _STANDALONE_PLUGIN_PRIVATE_CPP_KINDS:
            continue
        if (any(isinstance(a, ast.Starred) for a in call.args) or
                any(k.arg is None for k in call.keywords)):
            return False
        vis_node = None
        for kw in call.keywords:
            if kw.arg == "visibility":
                vis_node = kw.value
                break
        if vis_node is not None:
            vis = _eval_starlark_str_seq(vis_node, bindings)
        else:
            vis = default_visibility
        if not _is_package_private_visibility(vis, pkg):
            return False

    return True


def discover_standalone_mujoco_plugin_packages(files, read, is_symlink=None):
    """Returns frozenset of package directories (e.g. `'sim/rebuilt'` or `''`)
    in a standalone robot repository whose BUILD/BUILD.bazel passes
    `_is_verified_standalone_mujoco_plugin_build`. Fails closed on symlinks,
    duplicate BUILD/BUILD.bazel files, or read/parse errors."""
    builds_by_pkg = {}
    for path in sorted(files):
        if not _is_in_scanned_tree(path):
            continue
        if posixpath.basename(path) not in STARLARK_BASENAMES:
            continue
        pkg = posixpath.dirname(path)
        builds_by_pkg.setdefault(pkg, []).append(path)

    verified = set()
    for pkg, paths in sorted(builds_by_pkg.items()):
        if len(paths) != 1:
            continue
        path = paths[0]
        if is_symlink is not None and is_symlink(path):
            continue
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"), filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError):
            continue
        if _is_verified_standalone_mujoco_plugin_build(pkg, tree):
            verified.add(pkg)
    return frozenset(verified)


def _owning_bazel_package(path, build_pkgs):
    """Nearest ancestor directory of `path` present in `build_pkgs`, or None."""
    cur = posixpath.dirname(path)
    while True:
        if cur in build_pkgs:
            return cur
        if not cur:
            return None
        cur = posixpath.dirname(cur)


def run_mujoco_checks(files, read, out=sys.stdout, is_symlink=None,
                      mujoco_plugin_packages=frozenset()):
    """Runs scan_mujoco_labels over every tracked Starlark file outside
    MUJOCO_PACKAGE and checks every `MODULE.bazel` / `*.MODULE.bazel` file.
    `BUILD` / `BUILD.bazel` files of verified standalone MuJoCo plugin packages
    (`mujoco_plugin_packages`) may reference `@mujoco` dependency labels while
    remaining forbidden from loading `@mujoco` or `//talOS/simulation/mujoco`.
    Returns the number of failures; fails closed on symlinks or unreadable /
    unparsable files."""
    failures = 0
    scanned = 0
    for path in sorted(files):
        is_mod = _is_module_bazel_file(path)
        is_star = _is_starlark_file(path)
        if is_symlink is not None and (
                is_mod or is_star or path.startswith("talOS/")) and (
                is_symlink(path)):
            failures += 1
            print(f"VIOLATION {path}: symlink cannot be verified statically "
                  f"for @mujoco confinement (fail closed)", file=out)
            continue
        if is_mod:
            try:
                tree = ast.parse(read(path).removeprefix("\ufeff"),
                                 filename=path)
            except (OSError, UnicodeDecodeError, SyntaxError) as exc:
                failures += 1
                print(f"VIOLATION {path}: cannot scan MODULE.bazel for "
                      f"@mujoco: {exc} (fail closed)", file=out)
                continue
            for line, detail in _scan_module_bazel(path, tree):
                failures += 1
                print(f"VIOLATION {path}:{line}: {detail}", file=out)
            for line, detail in scan_mujoco_labels(path, tree):
                failures += 1
                print(f"VIOLATION {path}:{line}: {detail}", file=out)
            continue
        if path.startswith(MUJOCO_PACKAGE) or not is_star:
            continue
        scanned += 1
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"), filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot scan for @mujoco: {exc} "
                  f"(fail closed)", file=out)
            continue
        allow_mujoco_dep = (
            posixpath.basename(path) in STARLARK_BASENAMES and
            posixpath.dirname(path) in mujoco_plugin_packages
        )
        for line, detail in scan_mujoco_labels(
                path, tree, allow_mujoco_dep=allow_mujoco_dep):
            failures += 1
            print(f"VIOLATION {path}:{line}: {detail}", file=out)
    if not failures:
        print(f"MuJoCo dependency check passed ({scanned} Starlark file(s) "
              f"outside {MUJOCO_PACKAGE})", file=out)
    return failures


def _main_repo_label(pkg, label):
    """`package:name` of a label written in `pkg`'s BUILD file, or None for
    one in another repository."""
    for prefix in ("@@_main//", "@_main//", "@@talos//", "@talos//", "@@//",
                   "@//"):
        if label.startswith(prefix):
            label = "//" + label[len(prefix):]
            break
    if label.startswith("@"):
        return None
    if label.startswith("//"):
        body = label[2:]
        if ":" in body:
            return body
        return f"{body}:{body.rsplit('/', 1)[-1]}"
    return f"{pkg}:{label.removeprefix(':')}"


# Rule kinds the public library check knows, each with the files it may be
# loaded from (None: native). HEADER_KINDS are those whose dependents
# receive headers, with the attribute that carries them: a cc_library or
# objc_library hands on its `deps` (not its `implementation_deps`), an alias
# is its `actual`, and the two message macros hand on what
# run_public_library_deps_checks' macro_labels says. Every other kind
# listed makes nothing robot code takes headers from: a binary, a test, a
# shared library (a `dynamic_deps` edge links, it passes no header), a
# Python library, a node, a file copy, a test suite, and these talOS ones,
# read from their definitions: talos_bundle (a rule whose only provider is
# DefaultInfo: the bundle directory and its run script), talos_graph_test
# and talos_sim (macros over a py_test or py_binary, a genrule and a
# private _talos_config_sources rule whose DefaultInfo holds at most the
# stamp of its generated-directory check), talos_sim_test, and
# config_source_test's two (config_source_test, an analysis test rule that
# returns AnalysisTestResultInfo, and config_source_tree, a fixture rule
# that writes a directory of empty files and returns only DefaultInfo),
# hosted_framework_test (an analysis test rule; AnalysisTestResultInfo
# only), link_refusal_test (a test rule whose only provider is
# DefaultInfo: its script and the status and messages of a rerun link), and
# talos_mujoco_gateway (a macro over cc_binary). A
# kind not listed, or a listed name loaded from another file,
# fails closed: a macro may make a library.
def _rules_cc(kind):
    return (None, "@rules_cc//cc:defs.bzl", f"@rules_cc//cc:{kind}.bzl")


_TALOS_CONTRACT = ("//talOS/build:contract.bzl",
                   "@talos//talOS/build:contract.bzl")
_TALOS_MUJOCO = ("//talOS/build:mujoco.bzl",
                 "@talos//talOS/build:mujoco.bzl")
_RULES_PYTHON = (None, "@rules_python//python:defs.bzl")
RULE_SOURCES = {
    "alias": (None,),
    "cc_binary": _rules_cc("cc_binary"),
    "cc_library": _rules_cc("cc_library"),
    "cc_shared_library": _rules_cc("cc_shared_library"),
    "cc_test": _rules_cc("cc_test"),
    "config_source_test": ("//talOS/build:config_source_test.bzl",),
    "config_source_tree": ("//talOS/build:config_source_test.bzl",),
    "copy_to_bin": ("@aspect_bazel_lib//lib:copy_to_bin.bzl",),
    "exports_files": (None,),
    "filegroup": (None,),
    "flatbuffer_cc_library": ("@flatbuffers//:build_defs.bzl",),
    "genrule": (None,),
    "hosted_framework_test": ("//talOS/build:hosted_framework_test.bzl",),
    "link_refusal_test": ("//talOS/build:link_refusal_test.bzl",),
    "objc_library": _rules_cc("objc_library"),
    "py_binary": _RULES_PYTHON,
    "py_library": _RULES_PYTHON,
    "py_test": _RULES_PYTHON,
    "robot_model_sync_test": ("//talOS/build:robot_model.bzl",),
    "talos_bundle": _TALOS_CONTRACT,
    "talos_cc_node": _TALOS_CONTRACT,
    "talos_cc_shared_node": _TALOS_CONTRACT,
    "talos_graph_test": _TALOS_CONTRACT,
    "talos_messages": _TALOS_CONTRACT,
    "talos_mujoco_gateway": _TALOS_MUJOCO,
    "talos_py_node": _TALOS_CONTRACT,
    "talos_sim": _TALOS_CONTRACT,
    "talos_sim_test": _TALOS_CONTRACT,
    "test_suite": (None,),
}
HEADER_KINDS = {"alias": "actual", "cc_library": "deps",
                "flatbuffer_cc_library": "deps", "objc_library": "deps",
                "talos_messages": "deps"}
# The attributes whose files a kind hands on or compiles: a header listed
# in one reaches the compile of whatever depends on the target with no
# `deps` edge, so the walk reads them as well (a filegroup or a genrule's
# outputs in a library's `hdrs` hands on its `srcs`).
FILE_ATTRS = {"cc_library": ("hdrs", "srcs", "textual_hdrs"),
              "filegroup": ("srcs",), "genrule": ("srcs",),
              "objc_library": ("hdrs", "non_arc_srcs", "srcs",
                               "textual_hdrs")}
# The macros among HEADER_KINDS: the targets a call makes besides its own
# name are named `<name>_<suffix>`, and the walk reads each as the call.
MESSAGE_MACROS = ("flatbuffer_cc_library", "talos_messages")
# Where talos_messages is defined: _talos_messages_model reads its body.
TALOS_MESSAGES_BZL = "talOS/build/contract.bzl"
# A visibility a macro gives its targets when the call names none, in place
# of the package default (talos_messages passes its own default on).
MACRO_DEFAULT_VISIBILITY = {"talos_messages": ("//visibility:public",)}
# Visibility that admits no robot code: talOS itself, Studio, the RoboRIO
# program and the tools package's own scripts. Any other entry (public, a
# robot, example or bench package, tools/scaffold_testdata's goldens, a
# package_group) lets robot code depend on the target.
_FRAMEWORK_ONLY_VISIBILITY = ("//talOS:", "//talOS/", "//studio:",
                              "//studio/", "//controller_processor/")


def _robot_visible(entries):
    """The entries of a visibility list that admit robot code."""
    admitted = []
    for entry in entries:
        label = entry
        for prefix in ("@@_main//", "@_main//", "@@talos//", "@talos//",
                       "@@//", "@//"):
            if label.startswith(prefix):
                label = "//" + label[len(prefix):]
                break
        if (label in ("//visibility:private", "//tools:__pkg__") or
                label.startswith(":") or
                label.startswith(_FRAMEWORK_ONLY_VISIBILITY)):
            continue
        admitted.append(entry)
    return admitted


def _eval_label_list(node, bindings, globs=None):
    """The labels a BUILD attribute lists: what `_eval_starlark_str_seq`
    reads, with a `select()` of a literal dict read as the union of its
    branches (every label any configuration could take), or None. With a
    `globs` list, a `glob()` adds no label and is appended to it (a file
    attribute's glob matches only its own package's source files)."""
    if (globs is not None and isinstance(node, ast.Call) and
            isinstance(node.func, ast.Name) and node.func.id == "glob"):
        globs.append(node)
        return []
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
            node.func.id == "select" and len(node.args) == 1 and
            isinstance(node.args[0], ast.Dict) and
            None not in node.args[0].keys and
            all(k.arg == "no_match_error" for k in node.keywords)):
        labels = []
        for value in node.args[0].values:
            branch = _eval_label_list(value, bindings, globs)
            if branch is None:
                return None
            labels.extend(branch)
        return labels
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_label_list(node.left, bindings, globs)
        right = _eval_label_list(node.right, bindings, globs)
        if left is not None and right is not None:
            return left + right
        return None
    return _eval_starlark_str_seq(node, bindings)


def _rule_kind(func, loads):
    """The kind of a rule call: its RULE_SOURCES name when it is that rule
    (native, or loaded from a file RULE_SOURCES gives it), else a
    description naming what it really is."""
    if not isinstance(func, ast.Name):
        return f"`{ast.unparse(func)}`"
    if func.id not in loads:
        if None in RULE_SOURCES.get(func.id, ()):
            return func.id
        return f"`{func.id}`"
    source, symbol = loads[func.id]
    if source in RULE_SOURCES.get(symbol, ()):
        return symbol
    return f"`{symbol}` loaded from {source}"


def _macro_dep_parts(node):
    """The parts of a `deps` / `actual` value inside talos_messages' body:
    ("user", None) for the caller's own `deps`, ("sibling", None) for a
    target the macro makes (":" + ...), ("fixed", label) for a label it
    adds itself, or None for anything else."""
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        if (isinstance(node.left, ast.Constant) and
                isinstance(node.left.value, str) and
                node.left.value.startswith(":")):
            return [("sibling", None)]
        left = _macro_dep_parts(node.left)
        right = _macro_dep_parts(node.right)
        return None if left is None or right is None else left + right
    if isinstance(node, (ast.List, ast.Tuple)):
        parts = []
        for elt in node.elts:
            part = _macro_dep_parts(elt)
            if part is None:
                return None
            parts.extend(part)
        return parts
    if isinstance(node, ast.Name) and node.id == "deps":
        return [("user", None)]
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        if (node.func.id == "list" and len(node.args) == 1 and
                not node.keywords and isinstance(node.args[0], ast.Name) and
                node.args[0].id == "deps"):
            return [("user", None)]
        if (node.func.id == "str" and len(node.args) == 1 and
                not node.keywords):
            return _macro_dep_parts(node.args[0])
        if (node.func.id == "Label" and len(node.args) == 1 and
                not node.keywords and
                isinstance(node.args[0], ast.Constant) and
                isinstance(node.args[0].value, str)):
            return [("fixed", node.args[0].value)]
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        if node.value.startswith(":"):
            return [("sibling", None)]
        return [("fixed", node.value)]
    return None


def _talos_messages_model(tracked, read):
    """The labels talos_messages adds to the `deps` of the libraries it
    makes, read from its definition (TALOS_MESSAGES_BZL): (labels, None),
    or (None, why) when the body names a dependency any other way. Its
    libraries' other `deps` are the call's own `deps`, and the targets it
    makes itself, whose `deps` are among those read here."""
    if TALOS_MESSAGES_BZL not in tracked:
        return None, f"{TALOS_MESSAGES_BZL} is not tracked"
    try:
        tree = ast.parse(read(TALOS_MESSAGES_BZL).removeprefix("﻿"),
                         filename=TALOS_MESSAGES_BZL)
    except (OSError, UnicodeDecodeError, SyntaxError) as exc:
        return None, f"{TALOS_MESSAGES_BZL}: cannot read or parse: {exc}"
    defs = [node for node in tree.body if isinstance(node, ast.FunctionDef)
            and node.name == "talos_messages"]
    if len(defs) != 1:
        return None, (f"{TALOS_MESSAGES_BZL}: {len(defs)} definitions of "
                      f"talos_messages, expected one")
    fixed = []
    for node in ast.walk(defs[0]):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute) and isinstance(func.value,
                                                          ast.Name):
            callee = func.attr if func.value.id == "native" else None
        else:
            callee = func.id if isinstance(func, ast.Name) else None
        if callee not in HEADER_KINDS:
            continue
        for keyword in node.keywords:
            if keyword.arg is None:
                return None, (f"{TALOS_MESSAGES_BZL}:{keyword.lineno}: "
                              f"talos_messages passes **kwargs to {callee}")
            if keyword.arg not in ("deps", "actual"):
                continue
            parts = _macro_dep_parts(keyword.value)
            if parts is None:
                return None, (f"{TALOS_MESSAGES_BZL}:{keyword.lineno}: "
                              f"talos_messages' {callee} {keyword.arg} "
                              f"`{ast.unparse(keyword.value)}` is not the "
                              f"caller's deps, a target it makes or a "
                              f"label constant")
            fixed.extend(label for kind, label in parts if kind == "fixed")
    return fixed, None


def run_public_library_deps_checks(files, read, out=sys.stdout):
    """Fails when a privileged target (RESTRICTED_INTERNAL_TARGETS,
    RESTRICTED_WIRE_TARGETS) is reached through the `deps` of a talOS
    library robot code may depend on, rather than through its
    `implementation_deps`: `deps` hands a library's headers, and those of
    everything its own `deps` reach, to every target that depends on it, so
    robot code could include the privileged target's headers (RULES.md 2).
    Every privileged target is visible to every talOS package, so any talOS
    library could wrap one.

    The walk starts from every rule in a tracked talOS BUILD file of a
    kind in HEADER_KINDS or FILE_ATTRS that is not testonly, not
    privileged itself (its visibility is the Bazel visibility check's), and
    whose visibility (its own, else the macro's default, else the package's
    `default_visibility`, else private) admits robot code
    (_robot_visible). //talOS/node:node and //talOS/devices:devices
    (PUBLIC_FRAMEWORK_LIBRARIES) must be among them. A testonly target is
    not a start: only a testonly target can depend on it, so nothing that
    ships does, and a robot's tests may reach framework internals through
    //talOS/node:testing and the other test fixtures by design.

    It follows `deps` transitively through every rule of this repository
    they name, an alias by its `actual` (in the package or another,
    chained), from the BUILD files' text. The message macros are modelled:
    flatbuffer_cc_library hands on its `deps` (its own are @flatbuffers
    targets), and talos_messages hands on its `deps` plus the labels its
    definition in TALOS_MESSAGES_BZL adds, read from that body on every run
    (_talos_messages_model); a target either makes beside its name
    (`<name>_<suffix>`) is read as the call. It also follows the FILE_ATTRS
    attributes (a filegroup, or a genrule by its own or an output's name,
    by its `srcs`) and refuses a file a privileged target lists
    (privileged_files) reached there, and a robot-visible `exports_files`
    of one: a header in a public library's `hdrs` reaches robot code with
    no `deps` edge. It fails closed when a BUILD
    file is missing or does not parse, a talOS BUILD file holds a rule of
    a kind not in RULE_SOURCES (a macro, or a known name loaded from
    another file) or a library with a computed name or visibility, a
    reached rule is not found exactly once (one a comprehension makes),
    its kind is not one of HEADER_KINDS or FILE_ATTRS, its `deps` /
    `actual` / file attributes are not string constants (a name loaded
    from a .bzl file, `**kwargs`, a select() that is not a dict literal of
    such lists; a dict literal's branches count as their union), or a file
    attribute's glob() is in a package holding a privileged target, whose
    files it may match. Another repository's labels end the
    walk. A repository without `talOS/` is not checked."""
    if not any(path.startswith("talOS/") for path in files):
        return 0
    privileged = frozenset(RESTRICTED_INTERNAL_TARGETS +
                           RESTRICTED_WIRE_TARGETS)
    tracked = set(files)
    parsed = {}
    failures = 0

    def violation(message):
        nonlocal failures
        failures += 1
        print(f"VIOLATION {message}", file=out)

    def package_rules(pkg):
        """(build, {name: [call]}, bindings, loads, [rule call],
        default visibility or None when computed, {genrule output: [call]}),
        or (None, why)."""
        if pkg in parsed:
            return parsed[pkg]
        build = next((f"{pkg}/{base}" for base in ("BUILD", "BUILD.bazel")
                      if f"{pkg}/{base}" in tracked), None)
        if build is None:
            parsed[pkg] = (None, f"no BUILD file in {pkg}/")
            return parsed[pkg]
        try:
            tree = ast.parse(read(build).removeprefix("﻿"),
                             filename=build)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            parsed[pkg] = (None, f"{build}: cannot read or parse: {exc}")
            return parsed[pkg]
        bindings = _collect_starlark_bindings(tree)
        loads, rules, calls = {}, {}, []
        default_visibility = ["//visibility:private"]
        statements = {id(stmt.value) for stmt in tree.body
                      if isinstance(stmt, ast.Expr)}
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            if (isinstance(node.func, ast.Name) and node.func.id == "load" and
                    node.args and isinstance(node.args[0], ast.Constant)):
                source = node.args[0].value
                if source.startswith(":"):
                    source = f"//{pkg}{source}"
                for arg in node.args[1:]:
                    if isinstance(arg, ast.Constant):
                        loads[arg.value] = (source, arg.value)
                for keyword in node.keywords:
                    if keyword.arg and isinstance(keyword.value, ast.Constant):
                        loads[keyword.arg] = (source, keyword.value.value)
                continue
            if isinstance(node.func, ast.Name) and node.func.id == "package":
                for keyword in node.keywords:
                    if keyword.arg in (None, "default_visibility"):
                        default_visibility = (
                            None if keyword.arg is None else
                            _eval_starlark_str_seq(keyword.value, bindings))
                continue
            named = False
            for keyword in node.keywords:
                if keyword.arg == "name":
                    named = True
                    name = _eval_starlark_str(keyword.value, bindings)
                    if name is not None:
                        rules.setdefault(name, []).append(node)
            if named or id(node) in statements:
                calls.append(node)
        # A genrule's outputs, by name: a label naming one is the genrule.
        outputs = {}
        for name, made in rules.items():
            for call in made:
                if _rule_kind(call.func, loads) != "genrule":
                    continue
                outs = next((k.value for k in call.keywords
                             if k.arg == "outs"), None)
                for out_name in (_eval_starlark_str_seq(outs, bindings) or []
                                 if outs is not None else []):
                    outputs.setdefault(out_name, []).append(call)
        parsed[pkg] = (build, rules, bindings, loads, calls,
                       default_visibility, outputs)
        return parsed[pkg]

    def keyword_value(call, attr):
        return next((k.value for k in call.keywords if k.arg == attr), None)

    starts, exported = [], []
    for build in sorted(f for f in files if f.startswith("talOS/") and
                        posixpath.basename(f) in STARLARK_BASENAMES):
        pkg = posixpath.dirname(build)
        found = package_rules(pkg)
        if found[0] is None:
            violation(f"{found[1]} (fail closed)")
            continue
        _, _, bindings, loads, calls, default_visibility, _ = found
        for call in calls:
            kind = _rule_kind(call.func, loads)
            if kind not in RULE_SOURCES:
                violation(f"{build}:{call.lineno}: a rule of kind {kind}, "
                          f"which the check does not know: it may make a "
                          f"library robot code takes headers from (fail "
                          f"closed)")
                continue
            if kind == "exports_files":
                exported.append((build, pkg, call, bindings,
                                 default_visibility))
                continue
            if kind not in HEADER_KINDS and kind not in FILE_ATTRS:
                continue
            name_node = keyword_value(call, "name")
            name = (None if name_node is None else
                    _eval_starlark_str(name_node, bindings))
            if name is None:
                violation(f"{build}:{call.lineno}: a {kind} whose name is "
                          f"not a string constant, so whether robot code "
                          f"may depend on it cannot be checked (fail "
                          f"closed)")
                continue
            testonly = keyword_value(call, "testonly")
            if (isinstance(testonly, ast.Constant) and
                    testonly.value in (True, 1)):
                continue
            label = f"{pkg}:{name}"
            if label in privileged:
                continue
            if any(k.arg is None for k in call.keywords):
                visibility = None
            elif keyword_value(call, "visibility") is not None:
                visibility = _eval_starlark_str_seq(
                    keyword_value(call, "visibility"), bindings)
            elif kind in MACRO_DEFAULT_VISIBILITY:
                visibility = list(MACRO_DEFAULT_VISIBILITY[kind])
            else:
                visibility = default_visibility
            if visibility is None:
                violation(f"{build}:{call.lineno}: //{label}'s visibility "
                          f"is not a list of string constants, so whether "
                          f"robot code may depend on it cannot be checked "
                          f"(fail closed)")
                continue
            if _robot_visible(visibility):
                starts.append(label)
    for library in PUBLIC_FRAMEWORK_LIBRARIES:
        if library not in starts:
            violation(f"//{library} is not among the libraries robot code "
                      f"may depend on that the walk starts from, so the "
                      f"check would pass without reading it (fail closed)")

    messages_model = None

    def macro_labels(kind, build, target, call, bindings, via):
        """The labels a message macro call hands on, as written, with the
        line of each, or None after reporting why not."""
        nonlocal messages_model
        labels = []
        node = keyword_value(call, "deps")
        if any(k.arg is None for k in call.keywords):
            node = None
        elif node is None:
            node = ast.List(elts=[])
        found = _eval_label_list(node, bindings) if node is not None else None
        if found is None:
            violation(f"{build}:{call.lineno}: the {kind} //{target}'s "
                      f"deps are not a list of string constants, so they "
                      f"cannot be checked ({via}; fail closed)")
            return None
        labels.extend((call.lineno, label) for label in found)
        if kind == "talos_messages":
            if messages_model is None:
                messages_model = _talos_messages_model(tracked, read)
                if messages_model[0] is None:
                    violation(f"{messages_model[1]}, so no talos_messages "
                              f"target can be checked ({via}; fail closed)")
            if messages_model[0] is None:
                return None
            labels.extend((call.lineno, label)
                          for label in messages_model[0])
        return labels

    privileged_packages = {target.split(":", 1)[0] for target in privileged}
    owned = {}

    def edge_labels(pkg, call):
        """The labels `call` lists in deps and implementation_deps, in
        `pkg`'s main-repository form; unreadable lists add none."""
        bindings = package_rules(pkg)[2]
        labels = set()
        for attr in ("deps", "implementation_deps"):
            node = keyword_value(call, attr)
            for label in (_eval_label_list(node, bindings) or []
                          if node is not None else []):
                labels.add(_main_repo_label(pkg, label))
        return labels

    def shared_header_libraries(pkg, target, call):
        """The libraries of `pkg`, not privileged, that a privileged
        target (`call`) depends on or that depend on it, directly."""
        rules, loads = package_rules(pkg)[1], package_rules(pkg)[3]
        mine = edge_labels(pkg, call)
        libraries = []
        for name, made in sorted(rules.items()):
            label = f"{pkg}:{name}"
            if label in privileged or len(made) != 1 or _rule_kind(
                    made[0].func, loads) not in ("cc_library",
                                                 "objc_library"):
                continue
            if label in mine or target in edge_labels(pkg, made[0]):
                libraries.append(made[0])
        return libraries

    def privileged_files(pkg):
        """{file label: the privileged target of `pkg` that lists it in a
        FILE_ATTRS attribute}. A header it shares with the `hdrs` or
        `textual_hdrs` of a library of its package that is not privileged
        and that it depends on, or that depends on it (through deps or
        implementation_deps), is that library's, unless its path is one the
        source scan forbids robot code to include: the library declares
        it, and the privileged target implements it or re-lists it."""
        if pkg in owned:
            return owned[pkg]
        owned[pkg] = {}
        found = package_rules(pkg)
        if pkg not in privileged_packages or found[0] is None:
            return owned[pkg]
        build, rules, bindings, loads = found[:4]
        for target in sorted(t for t in privileged
                             if t.split(":", 1)[0] == pkg):
            calls = rules.get(target.split(":", 1)[1], [])
            if len(calls) > 1:
                violation(f"{build}: {len(calls)} rules named "
                          f"'{target.split(':', 1)[1]}', so the files of the "
                          f"privileged //{target} cannot be told apart "
                          f"(fail closed)")
            if len(calls) != 1:
                # No such target: it lists no file.
                continue
            call = calls[0]
            listed, kind = [], _rule_kind(call.func, loads)
            for attr in FILE_ATTRS.get(kind, ()):
                node = keyword_value(call, attr)
                globs = []
                if any(k.arg is None for k in call.keywords):
                    labels = None
                elif node is None:
                    labels = []
                else:
                    labels = _eval_label_list(node, bindings, globs)
                if labels is None or globs:
                    violation(f"{build}:{call.lineno}: the privileged "
                              f"//{target}'s {attr} are not a list of string "
                              f"constants, so the files it owns cannot be "
                              f"told apart (fail closed)")
                    continue
                listed.extend(labels)
            reused = set()
            for library in shared_header_libraries(pkg, target, call):
                for attr in ("hdrs", "textual_hdrs"):
                    node = keyword_value(library, attr)
                    reused.update(
                        _main_repo_label(pkg, label) for label in
                        (_eval_label_list(node, bindings) or []
                         if node is not None else []))
            for label in listed:
                label = _main_repo_label(pkg, label)
                if label is None or (
                        label in reused and not _is_forbidden_include(
                            label.replace(":", "/", 1))):
                    continue
                owned[pkg].setdefault(label, target)
        return owned[pkg]

    # An exported file robot code may name is handed to it with no rule.
    for build, pkg, call, bindings, default_visibility in exported:
        node = keyword_value(call, "visibility")
        visibility = (["//visibility:public"] if node is None else
                      _eval_starlark_str_seq(node, bindings))
        names = (_eval_starlark_str_seq(call.args[0], bindings)
                 if call.args else None)
        if visibility is None or names is None:
            violation(f"{build}:{call.lineno}: exports_files whose files or "
                      f"visibility are not string constants, so what it "
                      f"hands robot code cannot be checked (fail closed)")
            continue
        if not _robot_visible(visibility):
            continue
        for name in names:
            label = _main_repo_label(pkg, name)
            owner = privileged_files(pkg).get(label)
            if owner is not None:
                violation(f"{build}:{call.lineno}: exports_files hands robot "
                          f"code //{label}, a file of the privileged "
                          f"//{owner} (RULES.md 2 / REQ-SAFE-27)")

    # A target is judged once, from the first start that reaches it: the
    # libraries every robot node links first, so a finding names the
    # shortest chain from them.
    seen = set()
    for library in dict.fromkeys(PUBLIC_FRAMEWORK_LIBRARIES +
                                 tuple(sorted(starts))):
        if library not in starts:
            continue
        # (target, the chain of labels from the start to it, whether it
        # was reached as a file)
        stack = [(library, (f"//{library}",), False)]
        while stack:
            target, chain, as_file = stack.pop()
            if target in seen:
                continue
            seen.add(target)
            via = " -> ".join(chain)
            pkg, name = target.split(":", 1)
            found = package_rules(pkg)
            if found[0] is None:
                violation(f"{via}: {found[1]} (fail closed)")
                continue
            build, rules, bindings, loads, _, _, outputs = found
            calls = rules.get(name, [])
            if not calls:
                calls = [
                    call for maker, made in rules.items()
                    if name.startswith(maker + "_") for call in made
                    if _rule_kind(call.func, loads) in MESSAGE_MACROS]
            if not calls:
                calls = outputs.get(name, [])
            if not calls and as_file:
                # A source file: whose it is was judged where it is listed.
                continue
            if len(calls) != 1:
                violation(f"{build}: {len(calls)} rules named '{name}', "
                          f"expected one ({via}; fail closed)")
                continue
            call = calls[0]
            kind = _rule_kind(call.func, loads)
            attr = HEADER_KINDS.get(kind)
            if attr is None and kind not in FILE_ATTRS:
                violation(f"{build}:{call.lineno}: //{target} is a {kind}, "
                          f"whose dependencies the check cannot see ({via}; "
                          f"fail closed)")
                continue
            # (line, label as written, attribute, whether a file attribute)
            edges = []
            if kind in MESSAGE_MACROS:
                found_labels = macro_labels(kind, build, target, call,
                                            bindings, via)
                if found_labels is None:
                    continue
                edges = [(lineno, label, attr, False)
                         for lineno, label in found_labels]
            for keyword in call.keywords if kind not in MESSAGE_MACROS else ():
                file_attr = keyword.arg in FILE_ATTRS.get(kind, ())
                if keyword.arg is not None and keyword.arg != attr and (
                        not file_attr):
                    continue
                globs = []
                if keyword.arg is None:
                    labels = None
                elif keyword.arg == "actual":
                    actual = _eval_starlark_str(keyword.value, bindings)
                    labels = None if actual is None else [actual]
                else:
                    labels = _eval_label_list(keyword.value, bindings,
                                              globs if file_attr else None)
                if labels is None:
                    what = keyword.arg or attr
                    violation(
                        f"{build}:{keyword.lineno}: //{target}'s {what} "
                        f"{'is' if what == 'actual' else 'are'} not "
                        f"{'a string constant' if what == 'actual' else 'a list of string constants'}, "
                        f"so they cannot be checked ({via}; fail closed)")
                    continue
                if globs and pkg in privileged_packages:
                    violation(f"{build}:{keyword.lineno}: //{target}'s "
                              f"{keyword.arg} glob() the package of a "
                              f"privileged target, whose files it may "
                              f"match ({via}; fail closed)")
                edges.extend((keyword.lineno, label, keyword.arg, file_attr)
                             for label in labels)
            for lineno, label, edge_attr, file_edge in edges:
                reached = _main_repo_label(pkg, label)
                if reached is None:
                    continue
                owner = privileged_files(reached.split(":", 1)[0]).get(
                    reached)
                if reached in privileged and len(chain) == 1:
                    violation(f"{build}:{lineno}: //{library} lists the "
                              f"privileged {label} in {edge_attr}, which "
                              f"hands its headers to robot code that depends "
                              f"on it; it belongs in implementation_deps "
                              f"(RULES.md 2 / REQ-SAFE-27)")
                elif reached in privileged:
                    violation(f"{build}:{lineno}: //{library} reaches the "
                              f"privileged //{reached} through {edge_attr} "
                              f"({via} -> //{reached}), which hands its "
                              f"headers to robot code that depends on it; it "
                              f"belongs in "
                              f"implementation_deps (RULES.md 2 / "
                              f"REQ-SAFE-27)")
                elif owner is not None:
                    violation(f"{build}:{lineno}: //{library} hands robot "
                              f"code //{reached}, a file of the privileged "
                              f"//{owner}, through //{target}'s {edge_attr} "
                              f"({via} -> //{reached}); a privileged "
                              f"target's files are its own (RULES.md 2 / "
                              f"REQ-SAFE-27)")
                else:
                    stack.append((reached, chain + (f"//{reached}",),
                                  file_edge))
    if not failures:
        print(f"Public library deps check passed ({len(set(starts))} talOS "
              f"targets robot code may depend on and the rules and files "
              f"they reach)", file=out)
    return failures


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
                      f"(RULES.md 5 / REQ-CONTRACT-16)", file=out)
                continue
            talos_pkg = f"talOS/{parts[1]}"
            if talos_pkg not in KNOWN_TALOS_PACKAGES:
                failures += 1
                print(f"VIOLATION {path}: unmapped talOS package "
                      f"`{talos_pkg}` is not assigned to a layer in "
                      f"tools/check_layers.py (RULES.md 5 / REQ-CONTRACT-16)",
                      file=out)
        elif has_talos_tree and root not in known_roots:
            failures += 1
            print(f"VIOLATION {path}: unmapped top-level Bazel root `{root}/` "
                  f"is not covered by OUTSIDE_TALOS in tools/check_layers.py "
                  f"and holds no {ROBOT_CONFIG} (RULES.md 5 / "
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


def discover_scanned_files(files, read):
    """Discovers every tracked source file and Starlark (`BUILD`, `BUILD.bazel`,
    `.bzl`) file under `bench/`, `examples/`, `tools/scaffold_testdata/`, and
    any other robot tree outside `talOS/`.

    Returns `(cpp_files, starlark_trees, read_errors)` where:
    - `cpp_files`: sorted list of files to scan as C++ (every tracked file
      not on `NON_CPP_BASENAMES`/`NON_CPP_SUFFIXES`, plus any file referenced
      via BUILD `hdrs`/`textual_hdrs`);
    - `starlark_trees`: sorted list of `(path, ast_tree)` pairs for every
      `BUILD`, `BUILD.bazel`, and `.bzl` file under the scanned roots;
    - `read_errors`: list of `(path, detail)` for any Starlark file that could
      not be read, decoded as UTF-8, or parsed (fail closed).
    """
    tracked_set = set(files)
    by_pkg = {}
    for path in files:
        if not _is_in_scanned_tree(path):
            continue
        # Record every file under each ancestor directory so package globs see
        # subdirectory files (e.g. `glob(["inc/*"])`).
        parts = path.split("/")
        for depth in range(len(parts)):
            pkg = "/".join(parts[:depth])
            rel = "/".join(parts[depth:])
            by_pkg.setdefault(pkg, []).append(rel)

    cpp_files = set()
    starlark_trees = []
    read_errors = []
    for path in sorted(files):
        if not _is_in_scanned_tree(path):
            continue
        if _is_starlark_file(path):
            try:
                content = read(path).removeprefix("\ufeff")
            except (OSError, UnicodeDecodeError) as exc:
                read_errors.append((path, f"cannot read Starlark file: {exc}"))
                continue
            try:
                tree = ast.parse(content, filename=path)
            except SyntaxError as exc:
                read_errors.append((path, f"cannot parse Starlark file: {exc}"))
                continue
            starlark_trees.append((path, tree))
            if os.path.basename(path) in STARLARK_BASENAMES:
                pkg = os.path.dirname(path)
                cpp_files.update(_extract_build_referenced_files(
                    path, tree, tracked_set, by_pkg.get(pkg, ())))
            continue
        if not _is_non_cpp_file(path):
            cpp_files.add(path)
    return sorted(cpp_files), starlark_trees, read_errors


def _is_exempt_cli_violation(violation, exempt_cli_files):
    allowed_headers = exempt_cli_files.get(violation.path)
    if not allowed_headers:
        return False
    if violation.kind != "forbidden-include":
        return False
    if violation.header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
        return False
    return violation.header in allowed_headers


def run_source_checks(files, read, exempt_cli_files=None, out=sys.stdout,
                      is_symlink=None, mujoco_plugin_packages=frozenset()):
    """Scans C++ sources and BUILD/`.bzl` files outside `talOS/` for RULES.md 2
    bypasses. Returns the number of failures."""
    if exempt_cli_files is None:
        exempt_cli_files = NON_NODE_CLI_FILES
    failures = 0
    non_symlink_files = []
    for path in files:
        if (is_symlink is not None and _is_in_scanned_tree(path) and
                is_symlink(path)):
            failures += 1
            print(f"VIOLATION {path}: symlink under scanned tree cannot be "
                  f"verified statically (fail closed)", file=out)
            continue
        non_symlink_files.append(path)

    cpp_files, starlark_trees, read_errors = discover_scanned_files(
        non_symlink_files, read)
    for path, detail in read_errors:
        failures += 1
        print(f"VIOLATION {path}: {detail} (fail closed)", file=out)

    build_pkgs = frozenset(
        posixpath.dirname(p) for p in non_symlink_files
        if _is_in_scanned_tree(p) and
        posixpath.basename(p) in STARLARK_BASENAMES)

    for path, tree in starlark_trees:
        is_plugin_build = (
            posixpath.basename(path) in STARLARK_BASENAMES and
            posixpath.dirname(path) in mujoco_plugin_packages)
        for violation in scan_starlark_ast(path, tree,
                                           mujoco_plugin=is_plugin_build):
            failures += 1
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} (RULES.md 2 / REQ-SAFE-27)", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        if not allowed_headers:
            failures += 1
            print(f"STALE non-node CLI exemption {path}: empty header list; "
                  f"delete the entry", file=out)
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                failures += 1
                print(f"VIOLATION {path}: exemption cannot allow {header} "
                      f"(NEVER_EXEMPT_INCLUDES)", file=out)

    used_exemptions = set()
    for path in cpp_files:
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot read source file: {exc} "
                  f"(fail closed)", file=out)
            continue
        in_plugin_pkg = (
            bool(mujoco_plugin_packages) and
            _owning_bazel_package(path, build_pkgs) in mujoco_plugin_packages)
        for violation in scan_cpp_text(
                path, text,
                mujoco_plugin=in_plugin_pkg,
                is_test_cpp=_is_plugin_test_cpp(path),
                exempt_cli=(path in exempt_cli_files)):
            if _is_exempt_cli_violation(violation, exempt_cli_files):
                used_exemptions.add((path, violation.header))
                continue
            failures += 1
            rule = violation.rule or "RULES.md 2 / REQ-SAFE-27"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                continue
            if (path, header) not in used_exemptions:
                failures += 1
                print(f"STALE non-node CLI exemption {path} ({header}): "
                      f"no exempted hit left; delete the entry", file=out)

    exempt_header_count = sum(len(h) for h in exempt_cli_files.values())
    if failures:
        print(f"{failures} RULES.md 2 C++ bypass check(s) failed", file=out)
    else:
        print(f"C++ devices-layer bypass check passed "
              f"({len(cpp_files)} source file(s), "
              f"{len(starlark_trees)} Starlark file(s), "
              f"{exempt_header_count} allowlisted CLI header(s))", file=out)
    return failures


# Robot Python reaches talOS only through the public `talos` API
# (ARCHITECTURE.md "Allowed dependencies"; RULES.md 2 and 7). Where that
# API is read from, and the C ABI header whose entry points robot code
# never names.
TALOS_PYTHON_PACKAGE = "talOS/python/talos/"
NODE_API_HEADER = "talOS/node_api/node_api.h"
# A string naming a private module or name under `talos` (an
# importlib.import_module / __import__ / sys.modules literal), and the C
# ABI's library, which robot code would load only to bypass the wrapper.
PRIVATE_TALOS_STRING_RE = re.compile(r"\btalos(?:\.[A-Za-z0-9_]+)*\._")
TALOS_LIBRARY_STRING = "libtalos_node"
C_ABI_SYMBOL_RE = re.compile(r"\b(talos_[a-z0-9_]+)\s*\(")
C_ABI_NAME_RE = re.compile(r"\btalos_[a-z0-9_]+\b")


def talos_python_api(files, read):
    """The names of the public `talos` modules that hand on the C ABI's
    ctypes binding without a leading underscore: ({module: names}, [problem]),
    or (None, []) when this repository holds no talOS/python/talos.

    Each `talos/<name>.py` without a leading underscore is a public module
    (`__init__.py` is `talos`). A name it binds by importing it from
    `talos._abi` (`lib`, the loaded libtalos_node) is the private binding's,
    unless its own `__all__` or talos' exports it (TalosError)."""
    sources = sorted(path for path in files
                     if path.startswith(TALOS_PYTHON_PACKAGE) and
                     path.endswith(".py") and
                     "/" not in path[len(TALOS_PYTHON_PACKAGE):])
    if not sources:
        return None, []
    blocked, exported, problems = {}, {}, []
    for path in sources:
        stem = path[len(TALOS_PYTHON_PACKAGE):-len(".py")]
        if stem.startswith("_") and stem != "__init__":
            continue
        module = "talos" if stem == "__init__" else f"talos.{stem}"
        try:
            tree = ast.parse(read(path).removeprefix("﻿"),
                             filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            problems.append(f"{path}: cannot read or parse the talos API: "
                            f"{exc}")
            continue
        names = set()
        exported[module] = set()
        for stmt in tree.body:
            if (isinstance(stmt, ast.ImportFrom) and stmt.level == 0 and
                    stmt.module == "talos._abi"):
                names.update(alias.asname or alias.name
                             for alias in stmt.names)
            elif (isinstance(stmt, ast.Assign) and
                  any(isinstance(t, ast.Name) and t.id == "__all__"
                      for t in stmt.targets)):
                value = stmt.value
                if not (isinstance(value, (ast.List, ast.Tuple)) and all(
                        isinstance(e, ast.Constant) and
                        isinstance(e.value, str) for e in value.elts)):
                    problems.append(f"{path}: __all__ is not a literal list "
                                    f"of strings")
                    continue
                exported[module] = {e.value for e in value.elts}
        blocked[module] = names
    for module, names in blocked.items():
        names -= exported[module] | exported.get("talos", set())
    return blocked, problems


def c_abi_symbols(files, read):
    """The C ABI's entry point names (NODE_API_HEADER), or an empty set when
    this repository holds none."""
    if NODE_API_HEADER not in files:
        return frozenset()
    try:
        return frozenset(C_ABI_SYMBOL_RE.findall(read(NODE_API_HEADER)))
    except (OSError, UnicodeDecodeError):
        return frozenset()


def _literal_string_tuple_names(tree, parents, expr):
    """When `expr` is a name proven to iterate only literal tuples of strings
    (directly or through an unmutated constant tuple binding) with no other
    binding, parameter shadowing, or global/nonlocal mutation in its scope,
    returns the tuple of those string names; otherwise None."""
    if not isinstance(expr, ast.Name):
        return None
    target_name = expr.id

    mutated_scope_names = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Global, ast.Nonlocal)):
            mutated_scope_names.update(node.names)

    def _scope_params(scope):
        if not isinstance(scope, (ast.FunctionDef, ast.AsyncFunctionDef,
                                  ast.Lambda)):
            return set()
        args = scope.args
        return {a.arg for a in (args.posonlyargs + args.args + args.kwonlyargs +
                                [a for a in (args.vararg, args.kwarg) if a])}

    def _iter_scope_nodes(scope):
        stack = list(ast.iter_child_nodes(scope))
        while stack:
            node = stack.pop()
            yield node
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                 ast.Lambda, ast.ClassDef)):
                continue
            if isinstance(node, (ast.ListComp, ast.SetComp, ast.DictComp,
                                 ast.GeneratorExp)):
                for sub in ast.walk(node):
                    if isinstance(sub, ast.NamedExpr):
                        yield sub
                continue
            stack.extend(ast.iter_child_nodes(node))

    def _bound_names(target):
        return {sub.id for sub in ast.walk(target) if isinstance(sub, ast.Name)}

    def _class_stmt_index(node, cls):
        direct = {id(stmt): idx for idx, stmt in enumerate(cls.body)}
        cur = node
        while cur is not None:
            idx = direct.get(id(cur))
            if idx is not None:
                return idx
            if cur is cls:
                return None
            cur = parents.get(cur)
        return None

    def _tuple_strings(node, scope_chain, seen=frozenset()):
        if isinstance(node, ast.Tuple):
            if all(isinstance(el, ast.Constant) and isinstance(el.value, str)
                   for el in node.elts):
                return tuple(el.value for el in node.elts)
            return None
        if not isinstance(node, ast.Name) or node.id in seen:
            return None
        name = node.id
        if name in mutated_scope_names:
            return None
        for j, scope in enumerate(scope_chain):
            if name in _scope_params(scope):
                return None
            class_body = None
            node_stmt_idx = None
            if isinstance(scope, ast.ClassDef):
                # Class-body statements execute sequentially and fall back to
                # enclosing scopes if a binding has not run yet (a later
                # statement, a conditional branch, or after `del`). Accept
                # class bindings only when every binding of `name` in the class
                # body is an unconditional top-level statement strictly before
                # `node`.
                node_stmt_idx = _class_stmt_index(node, scope)
                if node_stmt_idx is None:
                    return None
                class_body = {id(s): idx for idx, s in enumerate(scope.body)}
            rhs_list = []
            has_other = False
            for st in _iter_scope_nodes(scope):
                if isinstance(st, ast.Assign):
                    matching = [t for t in st.targets
                                if name in _bound_names(t)]
                    if matching:
                        if (class_body is not None and
                                (id(st) not in class_body or
                                 class_body[id(st)] >= node_stmt_idx)):
                            has_other = True
                        elif all(isinstance(t, ast.Name) and t.id == name
                                 for t in matching):
                            rhs_list.append(st.value)
                        else:
                            has_other = True
                elif isinstance(st, ast.AnnAssign):
                    if name in _bound_names(st.target):
                        if (class_body is not None and
                                (id(st) not in class_body or
                                 class_body[id(st)] >= node_stmt_idx)):
                            has_other = True
                        elif (isinstance(st.target, ast.Name) and
                                st.target.id == name and
                                st.value is not None):
                            rhs_list.append(st.value)
                        else:
                            has_other = True
                elif isinstance(st, ast.Delete):
                    if any(isinstance(t, ast.Name) and t.id == name
                           for t in st.targets):
                        has_other = True
                elif isinstance(st, (ast.AugAssign, ast.NamedExpr)):
                    if name in _bound_names(st.target):
                        has_other = True
                elif isinstance(st, (ast.For, ast.AsyncFor)):
                    if name in _bound_names(st.target):
                        has_other = True
                elif isinstance(st, ast.withitem) and st.optional_vars:
                    if name in _bound_names(st.optional_vars):
                        has_other = True
                elif isinstance(st, ast.ExceptHandler) and st.name == name:
                    has_other = True
                elif isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.ClassDef)) and st.name == name:
                    has_other = True
                elif isinstance(st, (ast.Import, ast.ImportFrom)):
                    if any((a.asname or a.name.split(".")[0]) == name
                           for a in st.names):
                        has_other = True
                elif isinstance(st, ast.Match):
                    for case in st.cases:
                        for sub in ast.walk(case.pattern):
                            if getattr(sub, "name", None) == name or (
                                    getattr(sub, "rest", None) == name):
                                has_other = True
            if has_other:
                return None
            if rhs_list:
                out = []
                for rhs in rhs_list:
                    resolved = _tuple_strings(rhs, scope_chain[j:],
                                              seen | {name})
                    if resolved is None:
                        return None
                    out.extend(resolved)
                return tuple(out)
        return None

    scope_chain = []
    cur = expr
    enclosing_comp = None
    while cur in parents:
        cur = parents[cur]
        if (enclosing_comp is None and
                isinstance(cur, (ast.ListComp, ast.SetComp, ast.DictComp,
                                 ast.GeneratorExp))):
            if any(target_name in _bound_names(g.target)
                   for g in cur.generators):
                enclosing_comp = cur
        elif isinstance(cur, (ast.FunctionDef, ast.AsyncFunctionDef,
                              ast.Lambda, ast.Module)):
            scope_chain.append(cur)
        elif isinstance(cur, ast.ClassDef) and not scope_chain:
            # PEP 227: a class body is never an enclosing lexical scope for
            # functions, lambdas, or nested classes defined inside it.
            scope_chain.append(cur)
    if not scope_chain or scope_chain[-1] is not tree:
        scope_chain.append(tree)

    if enclosing_comp is not None:
        if any(isinstance(sub, ast.NamedExpr) and
               target_name in _bound_names(sub.target)
               for sub in ast.walk(enclosing_comp)):
            return None
        out = []
        non_class_scopes = [s for s in scope_chain
                            if not isinstance(s, ast.ClassDef)]
        for gen_idx, g in enumerate(enclosing_comp.generators):
            if target_name not in _bound_names(g.target):
                continue
            if not (isinstance(g.target, ast.Name) and
                    g.target.id == target_name):
                return None
            # Only the outermost generator's iter evaluates in a class body.
            gen_scopes = scope_chain if gen_idx == 0 else non_class_scopes
            resolved = _tuple_strings(g.iter, gen_scopes)
            if resolved is None:
                return None
            out.extend(resolved)
        return tuple(out)

    if target_name in mutated_scope_names:
        return None
    for idx, scope in enumerate(scope_chain):
        if target_name in _scope_params(scope):
            return None
        iters = []
        has_other = False
        for st in _iter_scope_nodes(scope):
            if isinstance(st, (ast.For, ast.AsyncFor)):
                if target_name in _bound_names(st.target):
                    if (isinstance(st.target, ast.Name) and
                            st.target.id == target_name):
                        iters.append(st.iter)
                    else:
                        has_other = True
            elif isinstance(st, ast.Assign):
                if any(target_name in _bound_names(t) for t in st.targets):
                    has_other = True
            elif isinstance(st, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr)):
                if target_name in _bound_names(st.target):
                    has_other = True
            elif isinstance(st, ast.withitem) and st.optional_vars:
                if target_name in _bound_names(st.optional_vars):
                    has_other = True
            elif isinstance(st, ast.ExceptHandler) and st.name == target_name:
                has_other = True
            elif isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef,
                                 ast.ClassDef)) and st.name == target_name:
                has_other = True
            elif isinstance(st, (ast.Import, ast.ImportFrom)):
                if any((a.asname or a.name.split(".")[0]) == target_name
                       for a in st.names):
                    has_other = True
            elif isinstance(st, ast.Match):
                for case in st.cases:
                    for sub in ast.walk(case.pattern):
                        if getattr(sub, "name", None) == target_name or (
                                getattr(sub, "rest", None) == target_name):
                            has_other = True
        if has_other:
            return None
        if iters:
            out = []
            for it in iters:
                resolved = _tuple_strings(it, scope_chain[idx:])
                if resolved is None:
                    return None
                out.extend(resolved)
            return tuple(out)
    return None


ROBOT_SAFETY_PYTHON_NAMES = {
    "allow_untargeted_outputs": (
        "uses `allow_untargeted_outputs` (robot nodes must gate outputs on a "
        "live `talos.Target` instead of calling `allow_untargeted_outputs`)",
        "RULES.md 1 / REQ-SAFE-42",
    ),
    "TargetEnvelope": (
        "uses `TargetEnvelope` (target lanes must be read through "
        "`talos.Target` and written through `talos.TargetLane`, never raw "
        "`TargetEnvelope`)",
        "RULES.md 8",
    ),
    "_target_envelope": (
        "uses `_target_envelope` (target lanes must be read through "
        "`talos.Target` and written through `talos.TargetLane`, never raw "
        "target envelopes)",
        "RULES.md 8",
    ),
}
ROBOT_SAFETY_FORMAT_FIELD_RE = re.compile(
    r"\{[^{}!:]*\.(?:allow_untargeted_outputs|TargetEnvelope|"
    r"_target_envelope)\b"
)


def scan_python_text(path, text, api, symbols=frozenset(), talos_names=None,
                     *, exempt_cli=None):
    """RULES.md 1, 2, 7, and 8 violations in a robot Python file: a reach past
    the public `talos` API into a private name (a leading underscore, or a
    module's C ABI binding, `api` from talos_python_api; None: the leading
    underscore rule alone) or around it to the C ABI (`symbols`), into
    talos state through an object (_scan_python_objects; `talos_names` from
    talos_private_names), or (for non-test, non-CLI files) uses of
    `allow_untargeted_outputs`, `TargetEnvelope`, or `_target_envelope`."""
    violations = []
    in_cli = (path in NON_NODE_CLI_FILES) if exempt_cli is None else bool(
        exempt_cli)
    enforce_node_safety = not _is_test_or_fixture_path(path) and not in_cli

    def refuse(node, detail, rule=""):
        violations.append(SourceViolation(path, getattr(node, "lineno", 1),
                                          "python", detail, rule=rule))

    def refuse_safety(node, name):
        detail, rule = ROBOT_SAFETY_PYTHON_NAMES[name]
        refuse(node, detail, rule=rule)

    try:
        tree = ast.parse(text.removeprefix("﻿"), filename=path)
    except SyntaxError as exc:
        return [SourceViolation(path, exc.lineno or 1, "python",
                                f"does not parse as Python ({exc.msg}), so "
                                f"its imports cannot be checked (fail "
                                f"closed)")]

    def private(module, name):
        """Why `name` of `module` is not public, or None."""
        if name.startswith("_"):
            return f"`{module}.{name}` is private (a leading underscore)"
        if api is not None and name in api.get(module, ()):
            return (f"`{module}.{name}` is talos._abi's C ABI binding, "
                    f"which {module} only imports")
        return None

    def is_module(module):
        return module == "talos" or (api is not None and module in api)

    def resolve(node, module, segments):
        """Follows `segments` from `module`; refuses a private one."""
        for segment in segments:
            if enforce_node_safety and segment in ROBOT_SAFETY_PYTHON_NAMES:
                if not isinstance(node, ast.Attribute):
                    refuse_safety(node, segment)
                return None
            if module is None:
                if segment.startswith("_"):
                    refuse(node, f"reaches `{segment}` of an object of the "
                                 f"talos API, which is private")
                    return None
                continue
            why = private(module, segment)
            if why:
                refuse(node, f"{why}: robot Python uses only the public "
                             f"talos API")
                return None
            module = (f"{module}.{segment}" if is_module(
                f"{module}.{segment}") else None)
        return module

    # Every name bound to a talos module, wherever it is bound.
    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
    bound = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                parts = alias.name.split(".")
                if enforce_node_safety:
                    for part in parts:
                        if part in ROBOT_SAFETY_PYTHON_NAMES:
                            refuse_safety(node, part)
                if parts[0] != "talos":
                    continue
                module = resolve(node, "talos", parts[1:])
                if alias.asname:
                    if module is not None:
                        bound[alias.asname] = module
                else:
                    bound["talos"] = "talos"
        elif isinstance(node, ast.ImportFrom):
            parts = (node.module or "").split(".")
            module_blocked = False
            if enforce_node_safety:
                for part in parts:
                    if part in ROBOT_SAFETY_PYTHON_NAMES:
                        refuse_safety(node, part)
                        module_blocked = True
                for alias in node.names:
                    if alias.name in ROBOT_SAFETY_PYTHON_NAMES:
                        refuse_safety(node, alias.name)
            if node.level != 0 or parts[0] != "talos" or module_blocked:
                continue
            before = len(violations)
            resolve(node, "talos", parts[1:])
            if len(violations) > before:
                continue
            module = ".".join(parts)
            for alias in node.names:
                if alias.name == "*":
                    if api is not None and module != "talos" and (
                            module in api):
                        # Without __all__, * also brings what it imports.
                        refuse(node, f"`from {module} import *` brings in "
                                     f"names it only imports; name what "
                                     f"you use")
                    continue
                if enforce_node_safety and (
                        alias.name in ROBOT_SAFETY_PYTHON_NAMES):
                    continue
                before = len(violations)
                resolve(node, module, [alias.name])
                if len(violations) == before:
                    bound[alias.asname or alias.name] = (
                        f"{module}.{alias.name}")
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            if enforce_node_safety and node.attr in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.attr)
            if isinstance(node.ctx, ast.Load):
                chain = []
                root = node
                while isinstance(root, ast.Attribute):
                    chain.append(root.attr)
                    root = root.value
                if node.attr in symbols:
                    refuse(node, f"names the C ABI entry point `{node.attr}`: "
                                 f"robot Python reaches the C ABI only through "
                                 f"the talos API")
                if isinstance(root, ast.Name) and root.id in bound:
                    # Judge each chain once, from its outermost attribute.
                    parent_chain = getattr(node, "_talos_seen", False)
                    if not parent_chain:
                        for inner in ast.walk(node):
                            if isinstance(inner, ast.Attribute):
                                inner._talos_seen = True
                        resolve(node, bound[root.id], list(reversed(chain)))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id in ("getattr", "hasattr", "delattr",
                                "setattr") and node.args and isinstance(
                                    node.args[0], ast.Name) and (
                                        node.args[0].id in bound):
                name = node.args[1] if len(node.args) > 1 else None
                if isinstance(name, ast.Constant) and isinstance(
                        name.value, str):
                    resolve(node, bound[node.args[0].id], [name.value])
                    if node.func.id in ("setattr", "delattr"):
                        refuse(node, f"{node.func.id}() assigns or deletes "
                                     f"`{name.value}` on a talos module or "
                                     f"class, which changes what talos runs")
                else:
                    names = _literal_string_tuple_names(tree, parents, name)
                    if names is not None:
                        for attr_name in names:
                            resolve(node, bound[node.args[0].id], [attr_name])
                        if node.func.id in ("setattr", "delattr"):
                            refuse(node, f"{node.func.id}() assigns or deletes "
                                         f"attributes on a talos module or "
                                         f"class, which changes what talos "
                                         f"runs")
                    else:
                        refuse(node, f"{node.func.id}() on a talos module with a "
                                     f"computed name cannot be checked (fail "
                                     f"closed)")
            elif node.func.id in ("vars", "dir") and node.args and (
                    isinstance(node.args[0], ast.Name) and
                    node.args[0].id in bound):
                refuse(node, f"{node.func.id}() of a talos module reaches "
                             f"its private names")
        elif isinstance(node, ast.Constant) and isinstance(node.value,
                                                           (str, bytes)):
            value = (node.value.decode("latin-1")
                     if isinstance(node.value, bytes) else node.value)
            if PRIVATE_TALOS_STRING_RE.search(value):
                refuse(node, "names a private talos module or name in a "
                             "string (a dynamic import of it)")
            if TALOS_LIBRARY_STRING in value:
                refuse(node, f"names {TALOS_LIBRARY_STRING}, the C ABI's "
                             f"library: robot Python reaches it only "
                             f"through the talos API")
            for name in C_ABI_NAME_RE.findall(value):
                if name in symbols:
                    refuse(node, f"names the C ABI entry point `{name}` in "
                                 f"a string (a symbol lookup of it)")
        elif isinstance(node, ast.Name):
            if enforce_node_safety and node.id in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.id)
            elif node.id in symbols:
                refuse(node, f"names the C ABI entry point `{node.id}`")
        elif enforce_node_safety and isinstance(
                node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if node.name in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.name)
    talos_modules = {name for name, module in bound.items()
                     if is_module(module)}
    violations.extend(_scan_python_objects(
        path, tree, bound, talos_names, talos_modules,
        enforce_node_safety=enforce_node_safety))
    return violations


# Attributes that hand over a module's or a frame's variables, whatever the
# receiver: a function's globals (talos.devices' `lib` from any talos
# method), its default values, a namespace's __dict__, a closure's cells, a
# frame's globals and locals and the frames that lead to them. __class__,
# __mro__, __bases__ and __module__ lead only to a class or a module's name;
# reaching that module's state from there takes one of these, vars(),
# inspect or sys.modules, which are refused.
PYTHON_STATE_ATTRS = frozenset({
    "__globals__", "__dict__", "__closure__", "__builtins__",
    "__defaults__", "__kwdefaults__",
    "cell_contents", "f_globals", "f_locals", "f_builtins", "f_back",
    "gi_frame", "cr_frame", "ag_frame", "tb_frame",
})
# Methods that read or write an attribute by a name passed at run time, or
# hand over an object's fields as a value (`__getstate__` is its __dict__),
# whatever the receiver (`object.__getattribute__(obj, "_handle")`); and
# what binds a function to another object or lists every class
# (`__get__`, a bound method's or builtin's `__self__`, which for a builtin
# is the builtins module, `__subclasses__`).
PYTHON_REFLECTION_ATTRS = frozenset({
    "__getattribute__", "__getattr__", "__setattr__", "__delattr__",
    "__getstate__", "__setstate__", "__reduce__", "__reduce_ex__",
    "__get__", "__self__", "__subclasses__",
})
# Builtins that run code or hand over a namespace under names the scan
# cannot follow: refused wherever robot Python names them (unless the file
# binds the name itself).
PYTHON_REFUSED_BUILTINS = frozenset({
    "eval", "exec", "compile", "globals", "locals", "vars",
    "__builtins__", "__loader__", "__spec__",
})
# Callables whose arguments name what they reach: judged where called, and
# refused as a value (an alias, a functools.partial, a map), since the call
# made through the value cannot be seen.
PYTHON_DIRECT_CALLS = frozenset({
    "getattr", "hasattr", "setattr", "delattr", "__import__",
    "importlib.import_module", "operator.attrgetter", "operator.methodcaller",
})
GETATTR_BUILTINS = frozenset({"getattr", "hasattr", "setattr", "delattr"})
# Modules robot Python never imports: they load or run code by a name the
# scan cannot follow, hand over the builtins, or read and write the
# process's memory (ctypes and cffi reach any object's fields and every
# loaded symbol, libtalos_node's C ABI among them; a native library is a
# C++ node's).
PYTHON_REFUSED_MODULES = frozenset({
    "_ctypes", "builtins", "cffi", "code", "codeop", "ctypes", "imp",
    "importlib.abc", "importlib.machinery", "importlib.util", "pkgutil",
    "runpy", "zipimport",
})
# Modules some of whose members reach other objects' state: used only as
# `module.member` (never as a value or by `import *`, which would hide the
# member), and these members refused. importlib keeps only IMPORTLIB_MEMBERS.
INSPECT_STATE_FUNCTIONS = frozenset({
    "currentframe", "getattr_static", "getclosurevars", "getinnerframes",
    "getmembers", "getmembers_static", "getmodule", "getouterframes",
    "stack", "trace",
})
REFLECTIVE_MODULE_MEMBERS = {
    # The collector's object walks: every live object, or what one holds.
    "gc": frozenset({"garbage", "get_objects", "get_referents",
                     "get_referrers"}),
    # inspect functions that return a module, an object's members (private
    # ones included), a function's globals or frames.
    "inspect": INSPECT_STATE_FUNCTIONS,
    "importlib": frozenset(),
    "operator": frozenset(),
    # A Formatter reads a field's attributes as str.format does, from a
    # format string the scan does not see.
    "string": frozenset({"Formatter"}),
    "sys": frozenset(),
    # Binds a function to any object as its self.
    "types": frozenset({"MethodType"}),
}
IMPORTLIB_MEMBERS = frozenset({
    "import_module", "invalidate_caches", "metadata", "reload", "resources",
})
# A str.format replacement field that reads a private or dunder attribute
# (`"{0._handle}".format(motor)`).
PRIVATE_FORMAT_FIELD_RE = re.compile(r"\{[^{}!:]*\._")


def talos_private_names(files, read):
    """Every private name (a leading underscore, not a dunder) the talos
    package uses as an attribute, a definition, a variable or a string, with
    each class's `__x` also as its mangled `_<Class>__x`: the names a robot
    class extending a talos class must not use, since they may be the base
    class's own. None when this repository holds no talOS/python/talos or a
    file of it cannot be read (fail closed: every private name is then
    refused in such a class)."""
    sources = sorted(path for path in files
                     if path.startswith(TALOS_PYTHON_PACKAGE) and
                     path.endswith(".py") and
                     "/" not in path[len(TALOS_PYTHON_PACKAGE):])
    if not sources:
        return None
    names = set()
    for path in sources:
        try:
            tree = ast.parse(read(path).removeprefix("﻿"),
                             filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError):
            return None
        for cls in ast.walk(tree):
            if not isinstance(cls, ast.ClassDef):
                continue
            for node in ast.walk(cls):
                attr = node.attr if isinstance(node, ast.Attribute) else None
                if attr and attr.startswith("__") and not attr.endswith("__"):
                    names.add(f"_{cls.name.lstrip('_')}{attr}")
        for node in ast.walk(tree):
            if isinstance(node, ast.Attribute):
                names.add(node.attr)
            elif isinstance(node, ast.Name):
                names.add(node.id)
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                   ast.ClassDef)):
                names.add(node.name)
            elif isinstance(node, ast.Constant) and isinstance(node.value,
                                                               str):
                names.add(node.value)
    return frozenset(name for name in names
                     if name.isidentifier() and name.startswith("_") and
                     not (name.startswith("__") and name.endswith("__")))


def _scan_python_objects(path, tree, bound, talos_names=None,
                         talos_modules=frozenset(), *,
                         enforce_node_safety=False):
    """The reaches into talos state that go through an object rather than
    a name bound to a talos module (scan_python_text's second pass). What it
    cannot follow (a name, a module or a call it cannot see through) is
    refused, not passed; `talos_names` is talos_private_names', and
    `talos_modules` the names bound to a talos module."""
    violations = []

    def refuse(node, detail, rule=""):
        violations.append(SourceViolation(path, getattr(node, "lineno", 1),
                                          "python", detail, rule=rule))

    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node

    def method_of(function):
        """The class whose instances (or, for a classmethod, itself) a
        function receives as its first argument: one defined in that class's
        body and not a staticmethod. None otherwise."""
        cls = parents.get(function)
        if not isinstance(cls, ast.ClassDef) or not isinstance(
                function, (ast.FunctionDef, ast.AsyncFunctionDef)):
            return None
        if any(isinstance(d, ast.Name) and d.id == "staticmethod"
               for d in function.decorator_list):
            return None
        return cls

    def self_class(name_node):
        """The class a `self` or `cls` name is the receiver of: the method
        binding it as its first argument. None, not the file's own object,
        when a lambda, a function outside a class body, a staticmethod or a
        later argument binds it, or nothing does."""
        node = name_node
        while node in parents:
            node = parents[node]
            if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.Lambda)):
                continue
            args = node.args
            if name_node.id not in [
                    a.arg for a in (args.posonlyargs + args.args +
                                    args.kwonlyargs +
                                    [a for a in (args.vararg, args.kwarg)
                                     if a])]:
                continue
            first = (args.posonlyargs + args.args)[:1]
            if first and first[0].arg == name_node.id:
                return method_of(node)
            return None
        return None

    def root(expr):
        """The Name or `self.attr` an expression's value is part of: ('name',
        id), ('self', attr), or None."""
        while isinstance(expr, (ast.Attribute, ast.Subscript, ast.Starred)):
            if (isinstance(expr, ast.Attribute) and
                    isinstance(expr.value, ast.Name) and
                    expr.value.id in ("self", "cls")):
                return ("self", expr.attr)
            expr = expr.value
        if isinstance(expr, ast.Name) and expr.id not in ("self", "cls"):
            return ("name", expr.id)
        return None

    # Where each name and each self/cls attribute gets its value in this
    # file. A function parameter (but self or cls) is the caller's object.
    # `stashed` holds what a call may have stored in one (keyed by root()).
    # `attributes` holds every value an attribute of that name is given,
    # on any object or in a class body.
    params, values, self_values, modules = set(), {}, {}, {}
    functions, classes, matches, stashed = {}, {}, [], {}
    attributes, imported_non_talos = {}, set()
    star_talos = False

    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                             ast.Lambda)):
            args = node.args
            for arg in (args.posonlyargs + args.args + args.kwonlyargs +
                        [a for a in (args.vararg, args.kwarg) if a]):
                if arg.arg not in ("self", "cls"):
                    params.add(arg.arg)
            if not isinstance(node, ast.Lambda):
                functions.setdefault(node.name, []).append(node)
        elif isinstance(node, ast.ClassDef):
            classes.setdefault(node.name, []).append(node)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                name = alias.asname or alias.name.split(".")[0]
                modules[name] = alias.name if alias.asname else name
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0:
                for alias in node.names:
                    if alias.name == "*" and (node.module or "").split(
                            ".")[0] == "talos":
                        star_talos = True
                    elif node.module in REFLECTIVE_MODULE_MEMBERS:
                        modules[alias.asname or alias.name] = (
                            f"{node.module}.{alias.name}")
                    elif ((node.module or "").split(".")[0] != "talos" and
                          alias.name != "*"):
                        imported_non_talos.add(alias.asname or alias.name)
            else:
                for alias in node.names:
                    if alias.name != "*":
                        imported_non_talos.add(alias.asname or alias.name)
        elif isinstance(node, ast.ExceptHandler) and node.name:
            # The exception, with its traceback, is not the file's.
            values.setdefault(node.name, []).append(None)
        elif isinstance(node, ast.Match):
            matches.append(node)
        elif isinstance(node, ast.Call):
            # A call may store any argument in its receiver or in another
            # argument (`box.append(motor)`, `keep(box, motor)`).
            items = list(node.args) + [k.value for k in node.keywords]
            keys = [root(item) for item in items]
            if isinstance(node.func, ast.Attribute):
                keys.append(root(node.func.value))
            for key in set(k for k in keys if k is not None):
                if key[0] == "name" and key[1] in bound:
                    continue
                stashed.setdefault(key, []).extend(
                    item for item in items if root(item) != key)
        targets, value = [], None
        if isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
            value = node.value
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target])
        elif isinstance(node, (ast.For, ast.AsyncFor, ast.comprehension)):
            targets, value = [node.target], node.iter
        elif isinstance(node, ast.withitem) and node.optional_vars:
            targets, value = [node.optional_vars], node.context_expr
        elif isinstance(node, ast.NamedExpr):
            targets, value = [node.target], node.value
        in_class_body = isinstance(parents.get(node), ast.ClassDef)
        for target in targets:
            for sub in ast.walk(target):
                if isinstance(sub, ast.Name):
                    values.setdefault(sub.id, []).append(value)
                    if in_class_body:
                        attributes.setdefault(sub.id, []).append(value)
                elif isinstance(sub, ast.Attribute):
                    attributes.setdefault(sub.attr, []).append(value)
                    if (isinstance(sub.value, ast.Name) and
                            sub.value.id in ("self", "cls")):
                        self_values.setdefault(sub.attr, []).append(value)
    # A match statement's captures are its subject, or part of it.
    for match in matches:
        for case in match.cases:
            for sub in ast.walk(case.pattern):
                for name in (getattr(sub, "name", None),
                             getattr(sub, "rest", None)):
                    if isinstance(name, str):
                        values.setdefault(name, []).append(match.subject)

    file_bound = (set(values) | params | set(functions) | set(classes) |
                  set(modules) | set(bound))

    def qualname(expr):
        """The dotted name of a builtin the file does not rebind, of an
        imported module, or of a member reached from one; else None."""
        if isinstance(expr, ast.Name):
            if expr.id in modules:
                return modules[expr.id]
            return None if expr.id in file_bound else expr.id
        if isinstance(expr, ast.Attribute) and isinstance(
                expr.value, (ast.Name, ast.Attribute)):
            inner = expr.value
            if isinstance(inner, ast.Name) and inner.id not in modules:
                return None
            base = qualname(inner)
            return f"{base}.{expr.attr}" if base else None
        return None

    own_attrs, self_classes = {}, {}

    def class_attrs(cls):
        """The attributes a class assigns itself: on self or cls in its
        methods, or in its body."""
        if id(cls) not in own_attrs:
            names = set()
            for node in ast.walk(cls):
                if (isinstance(node, ast.Attribute) and
                        isinstance(node.ctx, (ast.Store, ast.Del)) and
                        isinstance(node.value, ast.Name) and
                        node.value.id in ("self", "cls") and
                        receiver_class(node.value) is cls):
                    names.add(node.attr)
            for stmt in cls.body:
                if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.ClassDef)):
                    names.add(stmt.name)
                for target in (stmt.targets if isinstance(stmt, ast.Assign)
                               else [getattr(stmt, "target", None)]):
                    for sub in ast.walk(target) if target else ():
                        if isinstance(sub, ast.Name):
                            names.add(sub.id)
            own_attrs[id(cls)] = names
        return own_attrs[id(cls)]

    def receiver_class(name_node):
        if id(name_node) not in self_classes:
            self_classes[id(name_node)] = self_class(name_node)
        return self_classes[id(name_node)]

    # What may hold an object this file did not make, as the least fixpoint
    # over keys: ("name", n) for a name (with a function's results and a
    # class's bases), ("self", a) for a self/cls attribute and ("attr", a)
    # for any attribute of that name. A key is tainted when one of its
    # values may be foreign under the taint found so far.
    sources = {}
    for name, items in values.items():
        sources.setdefault(("name", name), []).extend(items)
    for key, items in stashed.items():
        sources.setdefault(key, []).extend(items)
    for name, items in self_values.items():
        sources.setdefault(("self", name), []).extend(items)
    for name, items in attributes.items():
        sources.setdefault(("attr", name), []).extend(items)
    for name, nodes in functions.items():
        for function in nodes:
            sources.setdefault(("name", name), []).extend(
                [inner.value for inner in ast.walk(function)
                 if isinstance(inner, (ast.Return, ast.Yield,
                                       ast.YieldFrom)) and
                 inner.value is not None] + function.decorator_list)
    # ("class", n): a class that may extend talos (its bases, metaclass or
    # decorators), whose instances, the class itself included, are then
    # talos objects.
    for name, nodes in classes.items():
        for cls in nodes:
            bases = (cls.bases + [k.value for k in cls.keywords] +
                     cls.decorator_list)
            sources.setdefault(("class", name), []).extend(bases)
            sources.setdefault(("name", name), []).extend(bases)
    known = (set(values) | set(functions) | set(classes) | set(modules) |
             imported_non_talos | {
                 key[1] for key in stashed if key[0] == "name"})

    def may_be_foreign(expr, tainted):
        """Whether `expr` may be an object this file did not make, given the
        tainted keys: one from talos, a parameter, an exception, `super()`,
        self outside a method or in a class that extends talos, an unknown
        name under `from talos import *`, or a tainted key's value."""
        skip = set()
        for sub in ast.walk(expr):
            if id(sub) in skip:
                continue
            if isinstance(sub, ast.Attribute) and isinstance(
                    sub.value, ast.Name) and sub.value.id in ("self", "cls"):
                skip.add(id(sub.value))
                cls = receiver_class(sub.value)
                if cls is None or (("class", cls.name) in tainted and
                                   sub.attr not in class_attrs(cls)):
                    return True
                if sub.attr not in self_values or (
                        ("self", sub.attr) in tainted):
                    return True
            elif isinstance(sub, ast.Attribute):
                # x.name may be what the file gave any x.name.
                if ("attr", sub.attr) in tainted:
                    return True
            elif isinstance(sub, ast.Call) and qualname(
                    sub.func) in GETATTR_BUILTINS:
                # getattr(x, "name") is x.name; a computed name may be any.
                name = sub.args[1] if len(sub.args) > 1 else None
                if not (isinstance(name, ast.Constant) and
                        isinstance(name.value, str)):
                    return True
                if may_be_foreign(ast.Attribute(
                        value=sub.args[0], attr=name.value,
                        ctx=ast.Load()), tainted):
                    return True
                skip.update(id(n) for n in ast.walk(sub))
            elif isinstance(sub, ast.Name):
                if sub.id in ("self", "cls"):
                    cls = receiver_class(sub)
                    if cls is None or ("class", cls.name) in tainted:
                        return True
                    continue
                if sub.id in bound or sub.id in params:
                    return True
                if sub.id == "super" and sub.id not in file_bound:
                    return True
                if ("name", sub.id) in tainted:
                    return True
                if sub.id not in known and star_talos:
                    return True
        return False

    tainted, changed = set(), True
    while changed:
        changed = False
        for key, items in sources.items():
            if key not in tainted and any(
                    item is None or may_be_foreign(item, tainted)
                    for item in items):
                tainted.add(key)
                changed = True

    def extends_talos(cls):
        """Whether a class may extend a talos class: a base (or decorator,
        or metaclass) that may be one."""
        return ("class", cls.name) in tainted

    def foreign_self(name_node):
        """Whether a `self` or `cls` may be an object this file did not
        make: not a method's receiver, or one of a class extending talos."""
        cls = receiver_class(name_node)
        return cls is None or extends_talos(cls)

    def foreign(expr):
        return may_be_foreign(expr, tainted)

    def message_fields(expr):
        """Whether `expr` is a name whose every value iterates a talos
        message type's `fields` (talos.message_type(M).fields), which name
        its schema's fields: a message type no call is given (a setattr
        could change its fields). A str cannot be changed, so what a call
        stores in the name itself does not matter. A name a comprehension
        around `expr` binds takes its values from there alone (its own
        scope); any other from every binding in the file."""
        def message_type(e, seen=frozenset()):
            if isinstance(e, ast.Name) and e.id not in params and (
                    e.id not in seen and values.get(e.id) and
                    ("name", e.id) not in stashed):
                return all(v is not None and message_type(v, seen | {e.id})
                           for v in values[e.id])
            if not isinstance(e, ast.Call):
                return False
            func = e.func
            if isinstance(func, ast.Name):
                return bound.get(func.id) == "talos.message_type"
            return (isinstance(func, ast.Attribute) and
                    func.attr == "message_type" and
                    isinstance(func.value, ast.Name) and
                    bound.get(func.value.id) == "talos")
        if not isinstance(expr, ast.Name) or expr.id in params:
            return False
        bindings = values.get(expr.id)
        scope = expr
        while scope in parents:
            scope = parents[scope]
            if isinstance(scope, (ast.ListComp, ast.SetComp, ast.DictComp,
                                  ast.GeneratorExp)):
                # An unpacked target splits a field name: not proven.
                binds = [g.iter if isinstance(g.target, ast.Name) else None
                         for g in scope.generators
                         if any(isinstance(t, ast.Name) and t.id == expr.id
                                for t in ast.walk(g.target))]
                if binds:
                    bindings = binds
                    break
            elif isinstance(scope, (ast.FunctionDef, ast.AsyncFunctionDef,
                                    ast.Lambda, ast.ClassDef)):
                break
        return bool(bindings) and all(
            isinstance(v, ast.Attribute) and v.attr == "fields" and
            message_type(v.value) for v in bindings)

    # The file's methods that take an instance as self (not static or class
    # methods), and class-body names bound to one: reached through their
    # class, they run with whatever object the caller passes as self.
    plain_methods = set()
    for fn in (f for fs in functions.values() for f in fs):
        if method_of(fn) is not None and not any(
                isinstance(d, ast.Name) and d.id == "classmethod"
                for d in fn.decorator_list):
            plain_methods.add(fn.name)
    for cls_nodes in classes.values():
        for cls in cls_nodes:
            for stmt in cls.body:
                if isinstance(stmt, ast.Assign) and any(
                        isinstance(n, ast.Name) and n.id in plain_methods
                        for n in ast.walk(stmt.value)):
                    plain_methods.update(t.id for t in stmt.targets
                                         if isinstance(t, ast.Name))

    def may_be_class(expr, class_like=None):
        """Whether `expr` may be a class of this file, rather than an
        instance: its name (not called), `type(x)`, `x.__class__`, `cls`, or
        a name or function result whose values may be one (`class_like`, the
        names found to, as a least fixpoint)."""
        if class_like is None:
            class_like = class_names
        for sub in ast.walk(expr):
            if isinstance(sub, ast.Attribute) and sub.attr == "__class__":
                return True
            if isinstance(sub, ast.Call) and qualname(sub.func) == "type":
                return True
            if not isinstance(sub, ast.Name):
                continue
            if sub.id == "cls":  # a classmethod's receiver is a class
                return True
            parent = parents.get(sub)
            called = isinstance(parent, ast.Call) and parent.func is sub
            if sub.id in classes and not called:
                return True
            if sub.id in class_like and (not called or sub.id in functions):
                return True
        return False

    class_sources = {}
    for name, items in values.items():
        class_sources.setdefault(name, []).extend(
            v for v in items if v is not None)
    for name, nodes in functions.items():
        class_sources.setdefault(name, []).extend(
            r.value for f in nodes for r in ast.walk(f)
            if isinstance(r, (ast.Return, ast.Yield)) and r.value is not None)
    class_names, changed = set(), True
    while changed:
        changed = False
        for name, items in class_sources.items():
            if name not in class_names and any(
                    may_be_class(v, class_names) for v in items):
                class_names.add(name)
                changed = True

    def judge_attribute(node, receiver, name, store=False, call=None):
        """Judges `receiver.name` (an attribute, or getattr with a literal
        name); `call` is the call `node` is the function of, if any."""
        if enforce_node_safety and not isinstance(node, ast.Attribute) and (
                name in ROBOT_SAFETY_PYTHON_NAMES):
            detail, rule = ROBOT_SAFETY_PYTHON_NAMES[name]
            refuse(node, detail, rule=rule)
            return
        if name in PYTHON_STATE_ATTRS:
            refuse(node, f"reads `{name}`, which hands over a module's or "
                         f"frame's variables (talos' private ones included)")
            return
        if name in PYTHON_REFLECTION_ATTRS:
            refuse(node, f"uses `{name}`, which reads or writes an object's "
                         f"fields by a name the scan cannot follow")
            return
        if name == "__class__" and store:
            refuse(node, "assigns `__class__`, which gives an object (a talos "
                         "one included) another class's methods")
            return
        if name in plain_methods and may_be_class(receiver):
            first = call.args[0] if call is not None and call.args else None
            if not (isinstance(first, ast.Name) and
                    first.id in ("self", "cls") and
                    not foreign_self(first)):
                refuse(node, f"reaches the method `{name}` through its class "
                             f"other than as `{name}(self, ...)`, so it may "
                             f"run with any object (a talos one included) "
                             f"as self")
                return
        if not name.startswith("_") or name.startswith("__"):
            return
        if isinstance(receiver, ast.Name) and receiver.id in ("self",
                                                              "cls"):
            cls = self_class(receiver)
            if cls is None:
                refuse(node, f"reaches `{name}` of a `{receiver.id}` that is "
                             f"not a method's own receiver, so it may be any "
                             f"object (a talos one included)")
                return
            if not extends_talos(cls):
                return
            if talos_names is None or name in talos_names:
                refuse(node, f"uses `{name}` in a class that extends a talos "
                             f"class, where it may be the base class's "
                             f"private field: robot Python uses only the "
                             f"public talos API (rename it)")
            elif not store and name not in class_attrs(cls):
                refuse(node, f"reads `{name}`, which this class never assigns "
                             f"and so inherits from the talos class it "
                             f"extends: robot Python uses only the public "
                             f"talos API")
            return
        if isinstance(receiver, ast.Name) and receiver.id in bound:
            return
        if foreign(receiver) and (talos_names is None or name in talos_names):
            refuse(node, f"reaches `{name}` of an object this file did not "
                         f"make (a talos object, a parameter or one it "
                         f"stores): robot Python uses only the public talos "
                         f"API")

    def literal(node):
        return (node.value if isinstance(node, ast.Constant) and
                isinstance(node.value, str) else None)

    def judge_module(node, full):
        """Refuses a module imported by name at run time that robot Python
        must not reach that way."""
        parts = full.split(".")
        if enforce_node_safety:
            for part in parts:
                if part in ROBOT_SAFETY_PYTHON_NAMES:
                    detail, rule = ROBOT_SAFETY_PYTHON_NAMES[part]
                    refuse(node, detail, rule=rule)
                    return
        if parts[0] == "talos" and any(p.startswith("_") for p in parts):
            refuse(node, f"imports `{full}`, which is private: robot Python "
                         f"uses only the public talos API")
        elif parts[0] == "talos":
            refuse(node, f"imports the talos module `{full}` by a name at run "
                         f"time, whose attributes the check cannot follow: "
                         f"use an import statement")
        elif full in PYTHON_REFUSED_MODULES or (
                parts[0] in REFLECTIVE_MODULE_MEMBERS):
            refuse(node, f"imports `{full}` by a name at run time, which "
                         f"hides what it reaches")

    def judge_import(node, full):
        if full in PYTHON_REFUSED_MODULES or full.split(".")[0] in (
                PYTHON_REFUSED_MODULES):
            refuse(node, f"imports `{full}`, which loads or runs code by a "
                         f"name the scan cannot follow")

    def judge_member(node, full):
        """Refuses a member of a reflective module that reaches state
        (`full` is `module.member`)."""
        module, _, member = full.partition(".")
        if module == "importlib" and member not in IMPORTLIB_MEMBERS:
            refuse(node, f"uses `importlib.{member}`, which loads code by a "
                         f"name the scan cannot follow")
        elif member in REFLECTIVE_MODULE_MEMBERS.get(module, ()):
            refuse(node, f"uses {module}.{member}, which reaches modules, "
                         f"members, frames or memory (talos' private state "
                         f"included)")

    # sys.modules read by a literal name: what `import name` gives anyway.
    literal_modules = {id(node.value): node for node in ast.walk(tree)
                       if isinstance(node, ast.Subscript) and
                       literal(node.slice) is not None}
    for node in ast.walk(tree):
        parent = parents.get(node)
        called = isinstance(parent, ast.Call) and parent.func is node
        if isinstance(node, ast.Attribute):
            judge_attribute(node, node.value, node.attr,
                            store=not isinstance(node.ctx, ast.Load),
                            call=parent if called else None)
            base = node.value
            while isinstance(base, ast.Attribute):
                base = base.value
            if not isinstance(node.ctx, ast.Load) and isinstance(
                    base, ast.Name) and base.id in bound:
                refuse(node, f"assigns `{node.attr}` on a talos module or "
                             f"class, which changes what talos runs")
            if node.attr == "from_address":
                refuse(node, "uses from_address, which reads any object's "
                             "memory (a ctypes type another module hands "
                             "on)")
            full = qualname(node)
            if full and "." in full:
                if full.count(".") == 1:  # the outer attributes repeat it
                    judge_member(node, full)
                if full in PYTHON_DIRECT_CALLS and not called:
                    refuse(node, f"uses `{full}` as a value, which hides the "
                                 f"name it reaches: call it directly")
            if node.attr in ("format", "format_map"):
                # A format field reads attributes of its arguments.
                text = literal(node.value)
                if text is None:
                    refuse(node, f"calls `{node.attr}` on a format string "
                                 f"that is not a literal, whose fields the "
                                 f"scan cannot read (fail closed)")
                elif PRIVATE_FORMAT_FIELD_RE.search(text):
                    refuse(node, "a format field reads a private or dunder "
                                 "attribute (`{0._name}`), which the scan "
                                 "cannot follow to its object")
                elif (enforce_node_safety and
                      ROBOT_SAFETY_FORMAT_FIELD_RE.search(text)):
                    refuse(node, "a format field reads "
                                 "`allow_untargeted_outputs` or "
                                 "`TargetEnvelope`, which robot nodes must "
                                 "not use",
                           rule="RULES.md 1 / RULES.md 8")
            if (node.attr == "modules" and isinstance(node.value, ast.Name)
                    and modules.get(node.value.id) == "sys"):
                if id(node) not in literal_modules:
                    refuse(node, "uses sys.modules other than by a literal "
                                 "name, which can reach a talos module's "
                                 "private state")
                else:
                    judge_module(node, literal(
                        literal_modules[id(node)].slice))
        elif isinstance(node, ast.Name):
            full = qualname(node)
            if node.id in talos_modules and node.id not in params and (
                    isinstance(node.ctx, ast.Load)) and not (
                    isinstance(parent, ast.Attribute) and
                    parent.value is node) and not (
                        isinstance(parent, ast.Call) and
                        qualname(parent.func) in GETATTR_BUILTINS and
                        parent.args and parent.args[0] is node):
                # Its attributes are judged only as `talos.name`.
                refuse(node, f"uses the talos module `{node.id}` as a value, "
                             f"whose attributes (its C ABI binding among "
                             f"them) the check then cannot follow")
            if full in PYTHON_REFUSED_BUILTINS:
                refuse(node, f"uses `{full}`, which runs code or hands over "
                             f"a namespace under names the scan cannot "
                             f"follow ({full}() is refused in robot Python)")
            elif full in PYTHON_DIRECT_CALLS and not called:
                refuse(node, f"uses `{full}` as a value, which hides the name "
                             f"it reaches: call it directly")
            elif (node.id in modules and full in REFLECTIVE_MODULE_MEMBERS
                  and not (isinstance(parent, ast.Attribute) and
                           parent.value is node)):
                refuse(node, f"uses the `{full}` module as a value, which "
                             f"hides the member it reaches")
        elif isinstance(node, ast.Import):
            for alias in node.names:
                judge_import(node, alias.name)
                if alias.name.startswith("importlib.") and (
                        alias.name not in PYTHON_REFUSED_MODULES):
                    judge_member(node, ".".join(alias.name.split(".")[:2]))
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            module = node.module or ""
            judge_import(node, module)
            if module == "sys" and any(a.name == "modules"
                                       for a in node.names):
                refuse(node, "imports sys.modules, which can reach a talos "
                             "module's private state")
            for alias in node.names:
                if alias.name == "*" and module.split(".")[0] in (
                        REFLECTIVE_MODULE_MEMBERS):
                    refuse(node, f"`from {module} import *` hides which of "
                                 f"its members reach other objects' state: "
                                 f"name what you use")
                elif module in REFLECTIVE_MODULE_MEMBERS:
                    judge_member(node, f"{module}.{alias.name}")
        elif isinstance(node, ast.MatchClass):
            subject = node
            while subject in parents and not isinstance(subject, ast.Match):
                subject = parents[subject]
            for attr in node.kwd_attrs:
                judge_attribute(node, getattr(subject, "subject", node), attr)
        elif isinstance(node, ast.Call):
            name = qualname(node.func)
            if name in GETATTR_BUILTINS and len(node.args) > 1:
                field = literal(node.args[1])
                receiver = node.args[0]
                if field is not None:
                    judge_attribute(node, receiver, field,
                                    store=name in ("setattr", "delattr"))
                elif message_fields(node.args[1]):
                    pass
                elif (tuple_names := _literal_string_tuple_names(
                        tree, parents, node.args[1])) is not None:
                    if not (isinstance(receiver, ast.Name) and
                            receiver.id in bound):
                        for attr_name in tuple_names:
                            judge_attribute(
                                node, receiver, attr_name,
                                store=name in ("setattr", "delattr"))
                elif (isinstance(receiver, ast.Name) and
                      receiver.id in bound):
                    pass  # scan_python_text's first pass refuses it
                elif foreign(receiver):
                    refuse(node, f"{name}() with a computed name on an object "
                                 f"this file did not make cannot be checked "
                                 f"(fail closed)")
            elif name in ("operator.attrgetter", "operator.methodcaller"):
                names = (node.args if name == "operator.attrgetter"
                         else node.args[:1])
                for arg in names:
                    text = literal(arg)
                    if text is None or any(
                            part.startswith("_") or
                            part in PYTHON_STATE_ATTRS
                            for part in text.split(".")):
                        refuse(node, f"{name}() of a computed, private or "
                                     f"dunder name reaches what the scan "
                                     f"cannot follow")
                        break
                    if enforce_node_safety:
                        bad = next((part for part in text.split(".")
                                    if part in ROBOT_SAFETY_PYTHON_NAMES),
                                   None)
                        if bad is not None:
                            detail, rule = ROBOT_SAFETY_PYTHON_NAMES[bad]
                            refuse(node, detail, rule=rule)
                            break
            elif name == "importlib.import_module":
                package = next((k.value for k in node.keywords
                                if k.arg == "package"), None)
                if package is None and len(node.args) > 1:
                    package = node.args[1]
                target = literal(node.args[0]) if node.args else None
                if target is None:
                    refuse(node, "imports a computed module name, which "
                                 "cannot be checked (fail closed)")
                elif target.startswith("."):
                    base = literal(package) if package is not None else None
                    if base is None:
                        refuse(node, "imports a relative name against a "
                                     "package that cannot be checked (fail "
                                     "closed)")
                    else:
                        level = len(target) - len(target.lstrip("."))
                        parts = base.split(".")
                        parts = parts[:len(parts) - (level - 1)]
                        judge_module(node, ".".join(
                            parts + [target.lstrip(".")]))
                else:
                    judge_module(node, target)
            elif name == "__import__" and node.args:
                target = literal(node.args[0])
                fromlist = next((k.value for k in node.keywords
                                 if k.arg == "fromlist"), None)
                if fromlist is None and len(node.args) > 3:
                    fromlist = node.args[3]
                if target is None:
                    refuse(node, "imports a computed module name, which "
                                 "cannot be checked (fail closed)")
                    continue
                judge_module(node, target)
                if isinstance(fromlist, (ast.List, ast.Tuple)):
                    for item in fromlist.elts:
                        if literal(item) is not None:
                            judge_module(node, f"{target}.{literal(item)}")
    return violations


def run_python_checks(files, read, out=sys.stdout, is_symlink=None,
                      talos_files=None, talos_read=None,
                      exempt_cli_files=None):
    """Scans every tracked `.py` file in the robot trees the C++ scan reads
    (_is_in_scanned_tree; their tests included, which have talos.testing
    and talos.parity) for a reach past the public `talos` API (RULES.md 2
    and 7) and for RULES.md 1 & 8 safety bypasses in non-test, non-CLI
    files. A robot package named `talos` (a vendored copy that
    would shadow it) is refused. Symlinks are the C++ scan's to report.
    `talos_files`/`talos_read`, when given, provide the talOS repository's
    API metadata when checking a standalone robot repository. Returns the
    failure count."""
    if exempt_cli_files is None:
        exempt_cli_files = NON_NODE_CLI_FILES
    failures = 0
    meta_files = files if talos_files is None else talos_files
    meta_read = read if talos_read is None else talos_read
    api, problems = talos_python_api(meta_files, meta_read)
    for problem in problems:
        failures += 1
        print(f"VIOLATION {problem} (fail closed)", file=out)
    symbols = c_abi_symbols(meta_files, meta_read)
    talos_names = talos_private_names(meta_files, meta_read)
    scanned = 0
    for path in sorted(files):
        if not path.endswith(".py") or not _is_in_scanned_tree(path):
            continue
        if is_symlink is not None and is_symlink(path):
            continue
        scanned += 1
        parts = path.split("/")
        if "talos" in parts[:-1] or parts[-1] == "talos.py":
            failures += 1
            print(f"VIOLATION {path}: a robot module named `talos` shadows "
                  f"the framework's (RULES.md 7 / REQ-CONTRACT-15)",
                  file=out)
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot read Python file: {exc} (fail "
                  f"closed)", file=out)
            continue
        for violation in scan_python_text(
                path, text, api, symbols, talos_names,
                exempt_cli=(path in exempt_cli_files)):
            failures += 1
            rule = violation.rule or "RULES.md 2 / REQ-CONTRACT-15"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)
    if not failures:
        print(f"Python talos API check passed ({scanned} robot Python "
              f"file(s))", file=out)
    return failures


def tracked_files(root=None):
    """Returns tracked files from git (excluding gitlink submodule entries);
    fails closed on error or empty index."""
    proc = subprocess.run(
        ["git", "ls-files", "-s", "-z"], cwd=root,
        capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(
            f"git ls-files failed ({proc.returncode}): {proc.stderr.strip()}")
    files = []
    for entry in proc.stdout.split("\0"):
        if not entry:
            continue
        meta, sep, path = entry.partition("\t")
        if not sep or not path:
            continue
        mode = meta.split()[0]
        if mode == "160000":
            continue  # git submodule directory, not a source file
        files.append(path)
    if not files:
        raise RuntimeError(
            "git ls-files returned no tracked files (fail closed)")
    return files


def read_source_file(path, root=None):
    full = os.path.join(root, path) if root is not None else path
    if _has_symlink_component(full, root=root):
        raise OSError(f"refusing symlink path: {path}")
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    fd = os.open(full, flags)
    with os.fdopen(fd, "r", encoding="utf-8-sig") as f:
        return f.read()


def _read_utf8_file(full_path):
    with open(full_path, "r", encoding="utf-8-sig") as f:
        return f.read()


def _parse_runfiles_manifest(manifest_path):
    """Maps Bazel runfiles logical path -> target filesystem path."""
    mapping = {}
    with open(manifest_path, "rb") as f:
        for raw in f:
            line = raw.decode("utf-8", "surrogateescape").rstrip("\n")
            if not line:
                continue
            if line.startswith(" "):
                rpath, _, target = line[1:].partition(" ")
                rpath = (rpath.replace("\\s", " ")
                         .replace("\\n", "\n")
                         .replace("\\b", "\\"))
            else:
                rpath, _, target = line.partition(" ")
            if target:
                mapping[rpath] = target
    return mapping


def _collect_talos_api_from_dir(base_dir, follow_symlinks=False):
    """Collects {logical_path: full_path} for talOS/python/talos/*.py and
    talOS/node_api/node_api.h under `base_dir`."""
    found = {}
    py_dir = os.path.join(base_dir, "talOS", "python", "talos")
    if os.path.isdir(py_dir):
        for name in sorted(os.listdir(py_dir)):
            if not name.endswith(".py"):
                continue
            full = os.path.join(py_dir, name)
            if not follow_symlinks and os.path.islink(full):
                continue
            if os.path.isfile(full):
                found[f"{TALOS_PYTHON_PACKAGE}{name}"] = full
    hdr = os.path.join(base_dir, NODE_API_HEADER)
    if (follow_symlinks or not os.path.islink(hdr)) and os.path.isfile(hdr):
        found[NODE_API_HEADER] = hdr
    return found


def _has_complete_talos_api(found):
    has_py = any(
        p.startswith(TALOS_PYTHON_PACKAGE) and p.endswith(".py")
        and "/" not in p[len(TALOS_PYTHON_PACKAGE):]
        for p in found
    )
    return has_py and NODE_API_HEADER in found


def _load_standalone_talos_api(talos_root):
    """Locates talOS/python/talos/*.py and talOS/node_api/node_api.h for
    standalone robot repository checks, searching `talos_root` and then
    Bazel runfiles (manifest or directory, including --build_python_zip and
    --nobuild_runfile_links). Fails closed if either is missing or unreadable.
    """
    found = _collect_talos_api_from_dir(talos_root, follow_symlinks=False)
    if _has_complete_talos_api(found):
        reader = (lambda p: read_source_file(p, root=talos_root))
        try:
            reader(NODE_API_HEADER)
        except (OSError, UnicodeDecodeError) as exc:
            raise RuntimeError(
                f"cannot read {NODE_API_HEADER} under {talos_root}: {exc} "
                f"(fail closed)") from exc
        return sorted(found), reader

    rf_env = dict(os.environ)
    repo = "_main"
    try:
        from python.runfiles import runfiles as bazel_runfiles
        rf = bazel_runfiles.Create()
        if rf is not None:
            rf_env.update(rf.EnvVars())
            repo = rf.CurrentRepository() or "_main"
    except ImportError:
        pass

    manifest = rf_env.get("RUNFILES_MANIFEST_FILE")
    if manifest and os.path.isfile(manifest):
        try:
            entries = _parse_runfiles_manifest(manifest)
        except OSError:
            entries = {}
        prefixes = (f"{repo}/",) if repo != "_main" else ("_main/", "talos/")
        for prefix in prefixes:
            rf_found = {}
            for rpath, target in entries.items():
                if not rpath.startswith(prefix):
                    continue
                rel = rpath[len(prefix):]
                if rel == NODE_API_HEADER or (
                    rel.startswith(TALOS_PYTHON_PACKAGE)
                    and rel.endswith(".py")
                    and "/" not in rel[len(TALOS_PYTHON_PACKAGE):]
                ):
                    if os.path.isfile(target):
                        rf_found[rel] = target
            if _has_complete_talos_api(rf_found):
                try:
                    _read_utf8_file(rf_found[NODE_API_HEADER])
                except (OSError, UnicodeDecodeError) as exc:
                    raise RuntimeError(
                        f"cannot read {NODE_API_HEADER} from runfiles "
                        f"manifest: {exc} (fail closed)") from exc
                return (sorted(rf_found),
                        lambda p, m=rf_found: _read_utf8_file(m[p]))

    rf_dir = rf_env.get("RUNFILES_DIR")
    if rf_dir and os.path.isdir(rf_dir):
        candidates = (repo,) if repo != "_main" else ("_main", "talos")
        for cand in candidates:
            base = os.path.join(rf_dir, cand)
            if os.path.isdir(base):
                rf_found = _collect_talos_api_from_dir(
                    base, follow_symlinks=True)
                if _has_complete_talos_api(rf_found):
                    try:
                        _read_utf8_file(rf_found[NODE_API_HEADER])
                    except (OSError, UnicodeDecodeError) as exc:
                        raise RuntimeError(
                            f"cannot read {NODE_API_HEADER} from runfiles: "
                            f"{exc} (fail closed)") from exc
                    return (sorted(rf_found),
                            lambda p, m=rf_found: _read_utf8_file(m[p]))

    missing = []
    if not any(p.startswith(TALOS_PYTHON_PACKAGE) for p in found):
        missing.append(f"{TALOS_PYTHON_PACKAGE}*.py")
    if NODE_API_HEADER not in found:
        missing.append(NODE_API_HEADER)
    raise RuntimeError(
        f"cannot locate talOS API metadata ({', '.join(missing)}) under "
        f"{talos_root} or Bazel runfiles (fail closed)")


def _resolve_root(arg_root):
    if arg_root is None:
        return os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
    if arg_root and not os.path.isabs(arg_root):
        base = os.environ.get("BUILD_WORKING_DIRECTORY")
        if base:
            return os.path.join(base, arg_root)
    return arg_root


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Checks Bazel layer dependencies and C++ RULES.md 2 bypasses.")
    parser.add_argument(
        "--source-only", action="store_true",
        help="Run only the C++ node-source bypass scan (no Bazel needed).")
    parser.add_argument(
        "--root", metavar="DIR",
        help="Check the git repository rooted at DIR (standalone robot repos "
             "without talOS/ run standalone Bazel layer checks plus source, "
             "Python, and MuJoCo checks; pass --source-only to skip Bazel).")
    args = parser.parse_args(argv)
    root = _resolve_root(args.root)
    if root is not None and not os.path.isdir(root):
        print(f"check_layers: --root is not a directory: {root}",
              file=sys.stderr)
        return 2

    failures = 0
    files = tracked_files(root=root)
    talos_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    target_root = os.path.realpath(root if root is not None else os.getcwd())
    standalone = (target_root != talos_root
                  and not any(p.startswith("talOS/") for p in files))
    reader = (lambda p: read_source_file(p, root=root))
    symlink_check = (lambda p: _has_symlink_component(
        os.path.join(root, p) if root is not None else p, root=root))
    plugin_packages = (
        discover_standalone_mujoco_plugin_packages(
            files, reader, is_symlink=symlink_check)
        if standalone else frozenset())
    talos_files, talos_read = None, None
    if standalone:
        try:
            talos_files, talos_read = _load_standalone_talos_api(talos_root)
        except RuntimeError as exc:
            print(f"check_layers: {exc}", file=sys.stderr)
            return 2
    if not args.source_only:
        if standalone:
            try:
                failures += run_standalone(
                    Bazel(cwd=root, standalone=True),
                    mujoco_plugin_packages=plugin_packages)
            except RuntimeError as exc:
                print(f"check_layers: {exc}", file=sys.stderr)
                return 2
        else:
            robots = robot_roots(files)
            failures += run(Bazel(robots, cwd=root), robots=robots)
    if not standalone:
        failures += run_layer_mapping_checks(files)
        failures += run_public_library_deps_checks(files, reader)
    failures += run_source_checks(
        files, reader,
        exempt_cli_files={} if standalone else None,
        is_symlink=symlink_check,
        mujoco_plugin_packages=plugin_packages)
    failures += run_python_checks(
        files, reader, is_symlink=symlink_check,
        talos_files=talos_files, talos_read=talos_read,
        exempt_cli_files={} if standalone else None)
    failures += run_mujoco_checks(
        files, reader, is_symlink=symlink_check,
        mujoco_plugin_packages=plugin_packages)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
