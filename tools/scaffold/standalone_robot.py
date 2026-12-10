"""Standalone robot repository scaffolding (`new_robot --standalone DIR`).

Owns copying `examples/robot_repo` according to `TEMPLATE`, substituting the
robot name and talOS checkout paths, validating `robot_manifest.bzl` against
the configuration resolver, writing the new workspace atomically, and printing
next-step guidance.
"""

import difflib
import os
import re
import shutil
import subprocess
import tempfile

from tools import sync_manifest

from .common import Refused, check_node_name, check_package_name, fill

# --standalone: the fixture a robot repository is copied from, relative to
# the talOS checkout.
FIXTURE = "examples/robot_repo"

COPY = "copy"
SUBSTITUTE = "substitute"
REPLACE = "replace"
LEAVE_OUT = "leave out"

# Every path of the fixture, and what a new robot repository takes of it. A
# key ending in "/" is a directory and everything under it. The copy reads
# only these paths. A key the fixture no longer has refuses it, and so does
# a file of the fixture that git tracks and no key covers (template_sources).
TEMPLATE = {
    # talOS's talos.bazelrc imported, and its status script for
    # --config=release, from talOS's checkout.
    ".bazelrc": SUBSTITUTE,
    ".bazelversion": COPY,
    # Repository CI: runs bazel test --config=ci //... and
    # talos/tools/check_commissioning.py --base on every push and pull request
    # once talOS is pinned as talos/.
    ".github/workflows/ci.yaml": COPY,
    # .bazelrc's import, .bazelversion and the default Python agree with the
    # talOS @talos is: every robot repository checks its own pin.
    "talos_pin_test.py": COPY,
    # robot_bundle installed by talOS's deploy.sh and described from the
    # install, away from the build: what the robot gets, which only the
    # robot's own repository builds.
    "bundle_install_test.py": COPY,
    "BUILD.bazel": COPY,
    # Deployment host/user/bundle facts for `./robot`, kept outside robot.toml
    # so config_sha256 never changes.
    "deploy.toml": COPY,
    # The module name, and talOS's checkout and its Studio pages' folder.
    "MODULE.bazel": SUBSTITUTE,
    # Thin executable front door (`./robot status|deploy|logs|fetch|diagnose`).
    "robot": COPY,
    # [robot] name; the left-out mechanisms' [[subsystems]] entries go.
    "robot.toml": SUBSTITUTE,
    # The left-out mechanisms' nodes and files go; the rest is checked
    # against the configuration resolver.
    "robot_manifest.bzl": SUBSTITUTE,
    # talOS's RULES.md 4 check (tools/check_commissioning.py) on the
    # robot's own history before a push: the robot's real configs are here.
    "prepush.sh": COPY,
    # The fixture's describes the fixture; the robot gets REPOSITORY_README.
    "README.md": REPLACE,
    # //:sim with Studio's bridge serves /drive: the robot's own Studio
    # wiring (robot.toml's [studio] webroot, //:sim's data).
    "studio_test.py": COPY,
    "subsystems/teleop.toml": COPY,
    "subsystems/telemetry.toml": COPY,
    # The fixture's example mechanisms: the robot gets the mechanisms its
    # team scaffolds and writes, with the first free CAN id and button.
    "gate/": LEAVE_OUT,
    "roller/": LEAVE_OUT,
    "subsystems/gate.toml": LEAVE_OUT,
    "subsystems/roller.toml": LEAVE_OUT,
    # Checks of talOS from a dependent repository (session_report on
    # talOS's recorded fixture session), nothing of the robot's.
    "talos_checks/": LEAVE_OUT,
}

REPOSITORY_README = """\
# @NAME@

A talos robot in its own repository. talOS's
`bazel run //tools:new_robot -- @NAME@ --standalone DIR` started it as a copy
of talOS's `examples/robot_repo` without that fixture's example mechanisms:
the hardware bridge, `teleop` and `telemetry` run, and nothing moves until
you add a mechanism.

| File | What it is |
|---|---|
| `robot.toml` | the robot: tick, timeouts, target policy, Studio, and `[[subsystems]]`, the only list of its nodes |
| `subsystems/*.toml` | one file per subsystem: its node, period, devices and parameters |
| `robot_manifest.bzl` | generated from `robot.toml` (`bazel run @talos//tools:sync_manifest -- robot.toml`); Bazel reads it because it cannot read TOML |
| `BUILD.bazel` | `manifest_sync_test`, `graph_test`, `robot_bundle`, `bundle_install_test` (the bundle installed with talOS's `deploy.sh` and run from there), `//:sim` (the robot against the simulator), `sim_smoke_test`, `studio_test`, `talos_pin_test`, `trace_test` (every test tag names a requirement of talOS's catalogue, or of this repository's own `docs/REQUIREMENTS.md` once it has one, whose rows then need tagged tests) |
| `robot_sim.toml` | the simulation-only config (it includes `robot.toml`, which never reads it): `new_subsystem` writes it with the first mechanism, with its `robot_sim_manifest.bzl` and their `sim_manifest_sync_test` and `sim_graph_test` in `BUILD.bazel`, and points `//:sim` at it |
| `MODULE.bazel` | talOS as `@talos`, and where Studio's pages are |
| `.bazelrc` | imports talOS's build flags (`talos.bazelrc`) from the same checkout; add this repository's own flags below the import |
| `.bazelversion` | the Bazel version, talOS's (`talos_pin_test` checks it, the import and the default Python) |
| `.bazelignore` | keeps `bazel test //...` out of `talos/`, where a git submodule of talOS goes (below); it does nothing while that directory does not exist |
| `.github/workflows/ci.yaml` | CI workflow running `bazel test --config=ci //...` and `python3 talos/tools/check_commissioning.py --base` on every push and pull request once talOS is pinned as `talos/` |
| `prepush.sh` | talOS's commissioning check on this repository's commits before a push (below) |
| `robot` | executable `./robot` wrapper (`bazel run @talos//tools:robot -- "$@"`) for `provision`, `deploy`, `status`, `logs`, `fetch`, `diagnose`, `rollback`, and `clean` |
| `deploy.toml` | deployment facts (`team`, main processor `address`/`ssh_user`, `[bundles].default`) read by `./robot`, outside `robot.toml` so `config_sha256` never changes |

```sh
bazel test //...                                              # every check above
bazel run //:sim -- --duration-s 10                           # the robot in simulation for 10 s
bazel run @talos//tools:new_subsystem -- <name> --lang cpp    # a mechanism (or --lang py)
(cd @TALOS@ && bazel build //studio:web_dist)                 # Studio's pages, once per talOS version
bazel run //:sim -- --start-studio-bridge                     # Studio at http://localhost:5800, /drive
./robot status                                                # check main processor after setting deploy.toml
./robot diagnose                                              # 1-command pit triage of the latest session
```

Bring-up and safety steps are in talOS's
[docs/BRINGUP.md](@TALOS@/docs/BRINGUP.md).
Device ids in subsystem files are placeholders until a person checks them
at the robot and sets `commissioned = true`.

Only a person at the robot sets `commissioned` or changes a CAN id or bus,
in a commit carrying the trailer `Commissioned-By: <name>`
(`git commit --trailer "Commissioned-By: <name>"`; talOS's
[docs/BRINGUP.md](@TALOS@/docs/BRINGUP.md#human-commissioning)).
`bash prepush.sh` runs talOS's check of that,
`bazel run @talos//tools:check_commissioning -- --base origin/main`, on
every commit in `origin/main..HEAD`: it prints each commit that adds, changes
or removes `commissioned`, a `can_id` or `bus`, an `include`, or a
`[[subsystems]]` `path` or `defaults` in a config without the trailer
(adding a mechanism's subsystem file counts, so that commit needs it too),
and exits 1. With no `origin/main` it exits 2. After the first push,
`bash prepush.sh --install` makes it git's `pre-push` hook (`prepush.sh
--hook "$@"`, which requires git's stdin pipe and runs `check_commissioning
--pre-push` on the pushed refs git passes on stdin — including non-HEAD
branches and tags, skipping deletions, and exiting 0 without judging `HEAD`
when stdin is empty because nothing is pushed), so a `git push` it refuses
sends nothing. If an executable custom `pre-push` hook already exists, `--install` moves it
to `pre-push.local` beside it and installs a wrapper that buffers stdin once
and feeds both hooks (undo with `mv <pre-push.local> <pre-push>` using the
paths `--install` printed; `core.hooksPath` differs from `.git/hooks/`);
git's stdin pipe must reach `--hook` unchanged (any wrapper that drops stdin
passes silently). After updating `prepush.sh` in an existing clone, remove
any `bash ./prepush.sh` line from your own hook and re-run
`bash prepush.sh --install` (`--install` refuses to chain a custom hook that
still has that line, and `git push` exits 2 on an older installed hook or a
custom hook omitting `--hook`). Local hooks do not cover `--no-verify`,
clones without `--install`, a wrapper dropping stdin, or a pre-upgrade
`bash ./prepush.sh` line behind a stdin-draining hook. `.github/workflows/ci.yaml`
runs `python3 talos/tools/check_commissioning.py --base` and `bazel test --config=ci //...`
in GitHub Actions on every push and pull request once talOS is pinned as the
`talos/` submodule, closing those local-hook exposures. `bazel test //...` does
not run commissioning checks: they judge git history, which a fresh copy does not have.

`robot_bundle` is what deployment installs on the robot's main processor. It
carries no Studio, so a deployed robot has no driver dashboard until its
`talos_bundle` in `BUILD.bazel` also names
`studio_bridge = "@talos//studio/bridge:studio_bridge"` and
`studio_webroot = ":studio_webroot"`, after Studio's pages are built (the
bundle refuses a webroot without them; talOS's
`examples/robot_repo/README.md`, "Studio").

In CI (and before building a Studio-bearing `robot_bundle`), build Studio's
pages in the talOS checkout first and require them in tests:

```sh
(cd @TALOS@ && bazel build //studio:web_dist)
bazel test --test_env=TALOS_REQUIRE_STUDIO_PAGES=1 //...
```

`//studio:web_dist` writes `STUDIO_STAMP.txt` with a hash of Studio's web
inputs (`studio/src/**` and `talOS/telemetry/telemetry.fbs`). If the `@talos`
pin moves without rebuilding `//studio:web_dist`, building `//:studio_webroot`,
`//:sim`, or a Studio-bearing `talos_bundle` fails closed naming the expected
and actual stamps and the rebuild command above. On a fresh clone before the
pages are built, `bazel test //...` (without `TALOS_REQUIRE_STUDIO_PAGES=1`)
still passes while `studio_test` checks the 503 response.

## Where talOS comes from

`MODULE.bazel` points `@talos` at the talOS checkout this repository was
made from, `@TALOS@`, with
`local_path_override`, and `studio_web` at the pages that checkout builds
(`@TALOS@/bazel-bin/studio/dist`); `.bazelrc` imports that checkout's
`talos.bazelrc` and runs its `tools/workspace_status.sh` for
`--config=release`. Moving one directory without the other breaks these
paths, and `talos_pin_test` fails when `.bazelrc` imports another
checkout's flags than `MODULE.bazel` builds. Two other ways to hold talOS:

- **A git submodule** (what a team's robot repository does): `git submodule
  add <talOS URL> talos`, then `path = "talos"` in `local_path_override`,
  `path = "talos/bazel-bin/studio/dist"` in `studio_web`, and in
  `.bazelrc` `import %workspace%/talos/talos.bazelrc` and
  `--workspace_status_command=talos/tools/workspace_status.sh`. The
  repository records the talOS commit it builds against, and a clone with
  `--recurse-submodules` builds anywhere; Studio's pages are built with
  `(cd talos && bazel build //studio:web_dist)`. `.bazelignore` already
  names `talos`, so `//...` does not descend into talOS's own packages.
- **`git_override`** in place of `local_path_override`:
  `git_override(module_name = "talos", remote = "<talOS URL>", commit =
  "<commit>")`. Bazel fetches talOS itself, but there is no checkout to
  build Studio's pages in (`studio_web` then needs some other checkout's
  folder, else Studio answers 503), and `new_subsystem --standalone`
  refuses a fetched talOS. Nor is there a `talos.bazelrc` on disk to
  import: copy that commit's `talos.bazelrc` into this repository and
  import `%workspace%/talos.bazelrc` (`talos_pin_test` then requires the
  copy to match the fetched talOS's), and copy or replace
  `tools/workspace_status.sh` the same way.

`MODULE.bazel.lock` records the resolved module graph. While `@talos` is a
`local_path_override` to a checkout that you update, it changes whenever
talOS's dependencies do, so `.gitignore` leaves it out; once talOS is pinned
by a submodule or `git_override`, delete that line and commit the lock.
"""

GITIGNORE = """\
# Bazel's output links.
/bazel-*
# Churns with an unpinned talOS; commit it once talOS is pinned (README.md).
/MODULE.bazel.lock
"""

# Where README.md's git submodule of talOS goes: not packages of this
# repository.
BAZELIGNORE = """\
# A git submodule of talOS (README.md): its packages are @talos's, not this
# repository's.
talos
"""

# Repository-relative files that must be written with executable permissions.
EXECUTABLE_FILES = frozenset({"robot"})


def check_robot_name(name):
    """Why `name` cannot name a robot, or None. A robot directory is a Bazel
    package and an import root beside talOS/, so it follows the node-name
    rules. It is no node, so it may be the name of a member the launcher
    adds."""
    problem = check_node_name(name) or check_package_name(name)
    return problem.replace("node name", "robot name", 1) if problem else None


def tracked_files(fixture):
    """Fixture-relative paths of the files git tracks under `fixture`, or
    None when it is not in a git work tree (a tarball, a Bazel runfiles
    copy) or git is missing."""
    try:
        result = subprocess.run(["git", "-C", fixture, "ls-files", "-z"],
                                capture_output=True, check=False)
    except OSError:
        return None
    if result.returncode:
        return None
    return [p for p in result.stdout.decode().split("\0") if p]


def action_of(path):
    """TEMPLATE's action for fixture file `path`, or None."""
    if path in TEMPLATE:
        return TEMPLATE[path]
    return next((action for key, action in TEMPLATE.items()
                 if key.endswith("/") and path.startswith(key)), None)


def template_sources(fixture):
    """{fixture-relative path: TEMPLATE action} of each file TEMPLATE
    copies, substitutes or replaces (directory keys are only left out).

    Refuses a TEMPLATE key the fixture lacks, and a file git tracks there
    that no key covers. Untracked files (a .DS_Store, an editor's backup)
    are neither copied nor refused. Where git cannot say what is tracked,
    the copy still reads only TEMPLATE's paths, so nothing unplaced reaches
    a robot; the tracked check runs where the fixture is a git checkout,
    as in talOS's CI and prepush (tools/check_robot_repo_scaffold.sh)."""
    missing = [key for key in TEMPLATE if not (
        os.path.isdir(os.path.join(fixture, key)) if key.endswith("/")
        else os.path.isfile(os.path.join(fixture, key)))]
    if missing:
        raise Refused(f"TEMPLATE (tools/new_robot.py) places "
                      f"{', '.join(missing)}, which {FIXTURE} no longer has")
    unplaced = [path for path in tracked_files(fixture) or ()
                if action_of(path) is None]
    if unplaced:
        raise Refused(f"{FIXTURE} has {', '.join(unplaced)}, which "
                      "TEMPLATE (tools/new_robot.py) does not place; say "
                      "there whether a robot repository copies it")
    return {key: action for key, action in TEMPLATE.items()
            if not key.endswith("/")}


def left_out(path):
    """Whether TEMPLATE leaves fixture `path` (a file, or a node package's
    path such as `gate/node`) out of a robot repository."""
    return any(path == key or (key.endswith("/") and path.startswith(key))
               for key, action in TEMPLATE.items() if action == LEAVE_OUT)


def replace_once(path, text, old, new):
    count = text.count(old) if isinstance(old, str) else len(
        old.findall(text))
    if count != 1:
        shown_old = old if isinstance(old, str) else old.pattern
        raise Refused(f"{FIXTURE}/{path} holds {count} copies of "
                      f"{shown_old!r}, not one; update TEMPLATE's "
                      "substitutions (tools/new_robot.py)")
    if isinstance(old, str):
        return text.replace(old, new)
    return old.sub(new, text)


def substitute(path, text, name, talos):
    """The fixture's `path` as robot `name`'s repository holds it, with
    talOS's checkout at `talos` relative to it."""
    if path == ".bazelrc":
        # An import names %workspace%, the repository's root, or an
        # absolute path; the status command is relative to that root.
        root = talos if os.path.isabs(talos) else f"%workspace%/{talos}"
        text = replace_once(path, text,
                            "\nimport %workspace%/../../talos.bazelrc\n",
                            f"\nimport {root}/talos.bazelrc\n")
        return replace_once(
            path, text,
            "--workspace_status_command=../../tools/workspace_status.sh\n",
            f"--workspace_status_command={talos}/tools/"
            "workspace_status.sh\n")
    if path == "MODULE.bazel":
        text = replace_once(path, text, 'module(\n    name = "robot",\n',
                            f'module(\n    name = "{name}",\n')
        text = replace_once(path, text, '    path = "../..",\n',
                            f'    path = "{talos}",\n')
        return replace_once(path, text,
                            '    path = "../../bazel-bin/studio/dist",\n',
                            f'    path = "{talos}/bazel-bin/studio/dist",\n')
    if path == "robot.toml":
        text = replace_once(path, text, '\nname = "robot_repo"\n',
                            f'\nname = "{name}"\n')
        for subsystem in sorted(TEMPLATE):
            if (subsystem.startswith("subsystems/")
                    and TEMPLATE[subsystem] == LEAVE_OUT):
                entry = re.compile(
                    r'\n\[\[subsystems\]\]\nname = "[a-z0-9_]+"\n'
                    f'path = "{re.escape(subsystem)}"\n')
                text = replace_once(path, text, entry, "")
        return text
    if path == "robot_manifest.bzl":
        def kept(line):
            match = re.fullmatch(r'    "(//[^"]*)",\n', line)
            return not (match and left_out(
                sync_manifest.label_path(match[1])))
        return "".join(line for line in text.splitlines(keepends=True)
                       if kept(line))
    raise AssertionError(f"TEMPLATE substitutes {path}, which substitute() "
                         "does not handle")


def check_manifest(files):
    """Refuses unless `files`' robot_manifest.bzl lists exactly what its
    robot.toml reads, as the repository's manifest_sync_test will check
    (its regenerate command, @talos//, is the repository's)."""
    manifest = files["robot_manifest.bzl"]
    known = {sync_manifest.label_path(lbl): lbl
             for lbl in sync_manifest.listed_labels(manifest)}
    with tempfile.TemporaryDirectory() as scratch:
        for path, content in files.items():
            full = os.path.join(scratch, path)
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8") as f:
                f.write(content)
        try:
            nodes, read = sync_manifest.resolve(scratch, "robot.toml",
                                                available=set(known))
        except (sync_manifest.ManifestError, sync_manifest.Stale) as err:
            raise Refused(f"the copied robot.toml does not resolve: {err}")
    expected = sync_manifest.render("robot.toml", nodes,
                                    [known[path] for path in read])
    # Past the docstring, which names the regenerate command.
    body = manifest.split('"""\n', 2)[-1]
    if expected.split('"""\n', 2)[-1] != body:
        diff = "".join(difflib.unified_diff(
            body.splitlines(keepends=True),
            expected.split('"""\n', 2)[-1].splitlines(keepends=True),
            "robot_manifest.bzl (copied)", "robot_manifest.bzl (robot.toml)"))
        raise Refused("the copied robot_manifest.bzl does not match its "
                      f"robot.toml; update TEMPLATE (tools/new_robot.py):\n"
                      f"{diff}")


def talos_path(talos_real, target):
    """(path, absolute) of the talOS checkout as `target`'s MODULE.bazel
    names it: relative, so the two directories can move together, as
    new_subsystem --standalone writes it; absolute when the only common
    ancestor is the filesystem's root, which a relative path would climb
    to."""
    common = os.path.commonpath([talos_real, target])
    if os.path.dirname(common) == common:
        return talos_real, True
    return os.path.relpath(talos_real, target).replace(os.sep, "/"), False


def plan_repository(talos_root, target_dir, name, fixture=None):
    """[(path, content)] of robot `name`'s repository at `target_dir`,
    copied from the fixture (default: `talos_root`'s), naming the talOS
    checkout at `talos_root`."""
    if problem := check_robot_name(name):
        raise Refused(problem)
    typed = os.path.abspath(target_dir)
    if os.path.islink(typed):
        raise Refused(f"{target_dir} is a symbolic link")
    talos_real = os.path.realpath(talos_root)
    target = os.path.realpath(typed)
    if target == talos_real or target.startswith(talos_real + os.sep):
        raise Refused(f"{target_dir} is inside the talOS checkout "
                      f"{talos_real}; a robot repository is a workspace "
                      "of its own, outside it")
    if os.path.lexists(typed):
        if not os.path.isdir(typed):
            raise Refused(f"{target_dir} already exists and is not a directory")
        if os.listdir(typed):
            raise Refused(f"{target_dir} already exists and is not empty")
    fixture = fixture or os.path.join(talos_real, FIXTURE)
    talos, _ = talos_path(talos_real, target)
    files = {}
    for path, action in template_sources(fixture).items():
        if action in (LEAVE_OUT, REPLACE):
            continue
        with open(os.path.join(fixture, path), encoding="utf-8") as f:
            text = f.read()
        if action == SUBSTITUTE:
            text = substitute(path, text, name, talos)
        files[path] = text
    files["README.md"] = fill(REPOSITORY_README, NAME=name, TALOS=talos)
    files[".gitignore"] = GITIGNORE
    files[".bazelignore"] = BAZELIGNORE
    check_manifest(files)
    # Under the target as given, not resolved: write_repository places each
    # file by its path relative to that same target, and a user reads the
    # directory they named. The real path serves only the checks above and
    # talOS's path from it.
    return [(os.path.join(typed, path), content)
            for path, content in sorted(files.items())]


def write_repository(target, writes):
    """Writes `writes` ([(path under target, content)]) as the directory
    `target`, all or nothing: into a hidden sibling, renamed into place
    (over an empty `target`) at the end, and removed on failure. An OSError
    is Refused."""
    typed = os.path.abspath(target)
    if os.path.lexists(typed):
        if os.path.islink(typed):
            raise Refused(f"cannot write {target}: target is a symbolic link")
        if not os.path.isdir(typed):
            raise Refused(
                f"cannot write {target}: target already exists and is not a directory")
    parent = os.path.dirname(typed)
    scratch = None
    try:
        os.makedirs(parent, exist_ok=True)
        scratch = tempfile.mkdtemp(
            prefix=f".{os.path.basename(typed)}.new-", dir=parent)
        for path, content in writes:
            rel_path = os.path.relpath(path, typed).replace(os.sep, "/")
            full = os.path.join(scratch, os.path.relpath(path, typed))
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8", newline="\n") as f:
                f.write(content)
            if rel_path in EXECUTABLE_FILES:
                os.chmod(full, 0o777 & ~current_umask())
        # mkdtemp's 0700, as a directory made by hand would be.
        os.chmod(scratch, 0o777 & ~current_umask())
        os.rename(scratch, typed)
    except OSError as err:
        if scratch is not None:
            shutil.rmtree(scratch, ignore_errors=True)
        raise Refused(f"cannot write {target}: {err}") from err


def current_umask():
    mask = os.umask(0)
    os.umask(mask)
    return mask


def repository_next_steps(target, talos):
    """The commands after --standalone: `target`, the new repository, and
    `talos`, the talOS checkout, as the person typed or sees them."""
    return f"""\
Next:
  cd {target}
  bazel test //...                      # graph, manifest, simulation and Studio checks
  bazel run //:sim -- --duration-s 10   # the robot against the simulator for 10 s
  Add a mechanism, then write its node (docs/BRINGUP.md):
    bazel run @talos//tools:new_subsystem -- <name> --lang cpp|py
  Deploy & pit triage (fill in `deploy.toml` first):
    ./robot status
    ./robot deploy
    ./robot diagnose
  Studio: its pages are built in the talOS checkout, once and after each talOS
  update; until then / and /drive answer 503 with the build command:
    (cd {talos} && bazel build //studio:web_dist)
    bazel run //:sim -- --start-studio-bridge   # http://localhost:5800, /drive
  Nothing is under version control yet: `git init` when you want it
  (README.md: talOS as a submodule). Include `Commissioned-By: <name>` on the
  first commit adding the generated configs (`git commit --trailer
  "Commissioned-By: <name>"`; REQ-DEV-33). `.github/workflows/ci.yaml` checks
  every push and PR in CI once talOS is pinned as `talos/`, and after the first
  push `bash prepush.sh --install` adds the same check locally (README.md)."""
