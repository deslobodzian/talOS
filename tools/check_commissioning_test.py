"""Unit tests for tools/check_commissioning.py on a scratch git repository.

Under RULES.md 4, an agent's commit that sets or changes `commissioned`,
changes a CAN id or bus (including via table header swaps, multiline/inline
tables, or unicode-escaped keys), re-points `include` or subsystem config
paths/defaults, or introduces unparseable TOML in a robot config fails; the
same change in an example no robot config points at, or by a person's commit
carrying `Commissioned-By: <name>`, passes.
"""

import functools
import io
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from unittest import mock

from tools import check_commissioning

MOTOR = "[motors.drive]\ntype = \"TalonFX\"\ncan_id = 1\n"
ROBOT = "[robot]\ncommissioned = false\n"
# The test's own git: no user configuration, and no `git maintenance`
# child after each commit and merge.
ENV = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
ENV.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
           GIT_CONFIG_COUNT="1", GIT_CONFIG_KEY_0="maintenance.auto",
           GIT_CONFIG_VALUE_0="false",
           GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
           GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")


def scratch():
    return tempfile.mkdtemp(dir=os.environ.get("TEST_TMPDIR"))


def is_oid(arg):
    return re.fullmatch(r"[0-9a-f]{40}|[0-9a-f]{64}", arg) is not None


def is_pure_read(args):
    """Whether the arguments alone fix what this read of the checker's
    prints, in any repository and under any configuration: git's version,
    the empty tree's id, a blob by its id, or a listing of a commit given
    by its full id (an object id names its content)."""
    if args in (("version",), ("hash-object", "-t", "tree", os.devnull)):
        return True
    if args[:2] == ("cat-file", "blob") and len(args) == 3:
        return is_oid(args[2])
    if args[-5:-1] == ("ls-tree", "-r", "-z", "--full-tree"):
        return is_oid(args[-1])
    if "--literal-pathspecs" in args:
        idx = args.index("--literal-pathspecs")
        if (args[idx:idx + 3] == ("--literal-pathspecs", "ls-tree", "-z")
                and idx + 4 < len(args)
                and is_oid(args[idx + 3])
                and args[idx + 4] == "--"):
            return True
    return False


def remembering_blob_read(read):
    """Cache `BlobBatch.read(oid)` by full object id across tests so identical
    blobs are read once without even starting `git cat-file --batch`."""
    answers = {}

    @functools.wraps(read)
    def wrapper(self, oid):
        if not is_oid(oid):
            return read(self, oid)
        if oid not in answers:
            answers[oid] = read(self, oid)
        return answers[oid]

    return wrapper


def remembering(read):
    """`read` (the checker's git or git_bytes), answering a pure read
    (is_pure_read) it has made before, in any test, from memory rather
    than from another git process: every checker run would otherwise
    spawn the same few reads again."""
    answers = {}

    @functools.wraps(read)
    def wrapper(*args):
        if not is_pure_read(args):
            return read(*args)
        if args not in answers:
            answers[args] = read(*args)
        return answers[args]

    return wrapper


PURE_READS = {name: remembering(getattr(check_commissioning, name))
              for name in ("git", "git_bytes")}
PURE_BLOB_READ = remembering_blob_read(check_commissioning.BlobBatch.read)


class ScratchRepository(unittest.TestCase):
    """Each test gets a scratch git repository, a copy of one its class
    builds once (`populate`). A slow host spawns a process in tens of
    milliseconds, so the helpers spawn git only where git must act: a copy
    replaces `git init` and the base commit, `head()` reads the ref, and
    the checker answers its pure reads (is_pure_read) from memory."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        root = scratch()
        cls.fixture = os.path.join(root, "repo")
        template = os.path.join(root, "template")  # No sample hooks to copy.
        os.mkdir(template)
        subprocess.run(["git", "init", "-q", f"--template={template}",
                        cls.fixture], env=ENV, capture_output=True, check=True)
        fixture = cls.__new__(cls)
        fixture.repo = cls.fixture
        fixture.tracked = None
        fixture.populate()
        cls.fixture_base = fixture.head()
        cls.fixture_files = fixture.files()  # All committed by populate.

    def populate(self):
        """Commits what every test of the class starts from."""
        raise NotImplementedError

    def setUp(self):
        for name, read in PURE_READS.items():
            patcher = mock.patch.object(check_commissioning, name, read)
            patcher.start()
            self.addCleanup(patcher.stop)
        blob_patcher = mock.patch.object(
            check_commissioning.BlobBatch, "read", PURE_BLOB_READ)
        blob_patcher.start()
        self.addCleanup(blob_patcher.stop)
        self.restart()

    def restart(self):
        """Starts over in a new copy of the class's repository, at its
        base commit."""
        self.repo = os.path.join(scratch(), "repo")
        shutil.copytree(self.fixture, self.repo, symlinks=True)
        self.base = self.fixture_base
        self.tracked = self.fixture_files
        cwd = os.getcwd()
        os.chdir(self.repo)
        self.addCleanup(os.chdir, cwd)

    def git(self, *args, check=True):
        # What git tracks is no longer known: commit() asks git again.
        self.tracked = None
        return self.run_git(*args, check=check)

    def run_git(self, *args, check=True):
        return subprocess.run(["git", *args], cwd=self.repo, env=ENV,
                              capture_output=True, text=True,
                              check=check).stdout

    def head(self):
        """HEAD's commit, read from the ref file git just wrote; through
        git only when it is elsewhere (packed, or a reftable)."""
        git_dir = os.path.join(self.repo, ".git")
        with open(os.path.join(git_dir, "HEAD"), encoding="ascii") as f:
            ref = f.read().strip()
        if not ref.startswith("ref: "):
            return ref
        try:
            with open(os.path.join(git_dir, ref[len("ref: "):]),
                      encoding="ascii") as f:
                return f.read().strip()
        except FileNotFoundError:
            return self.run_git("rev-parse", "HEAD").strip()

    def current_branch(self):
        git_dir = os.path.join(self.repo, ".git")
        with open(os.path.join(git_dir, "HEAD"), encoding="ascii") as f:
            ref = f.read().strip()
        if ref.startswith("ref: refs/heads/"):
            return ref[len("ref: refs/heads/"):]
        return self.run_git("rev-parse", "--abbrev-ref", "HEAD").strip()

    def put(self, path, text):
        full = os.path.join(self.repo, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w", encoding="utf-8") as f:
            f.write(text)

    def files(self):
        """The work tree's files and symlinks, the paths git would track."""
        out = set()
        for top, dirs, names in os.walk(self.repo):
            if top == self.repo:
                dirs.remove(".git")
            links = [d for d in dirs if os.path.islink(os.path.join(top, d))]
            rel = os.path.relpath(top, self.repo)
            out.update(os.path.normpath(os.path.join(rel, name))
                       for name in names + links)
        return frozenset(out)

    def commit(self, message, *trailers):
        """Commits the whole work tree. `commit -a` stages every change to
        a path git tracks, so `add -A`, another process, runs first only
        when a path might be untracked: one on disk that the last commit
        here did not hold, or any path after another git command."""
        files = self.files()
        args = ["commit", "-qm", message]
        if self.tracked is None or not files <= self.tracked:
            self.run_git("add", "-A")
        else:
            args[1] = "-aqm"
        for trailer in trailers:
            args += ["--trailer", trailer]
        self.run_git(*args)
        self.tracked = files


class CheckCommissioningTest(ScratchRepository):
    def populate(self):
        for root in ("bench/main_processor/configuration", "examples/robot"):
            self.put(f"{root}/robot.toml", ROBOT)
            self.put(f"{root}/subsystems/motor.toml", MOTOR)
        self.commit("base")

    def edit_configs(self, root):
        self.put(f"{root}/robot.toml", "[robot]\ncommissioned = true\n")
        self.put(f"{root}/subsystems/motor.toml", MOTOR.replace("= 1", "= 7"))

    # REQ-DEV-33, RULES.md 4
    def test_robot_config_commissioning_or_can_id_change_fails(self):
        self.edit_configs("bench/main_processor/configuration")
        self.commit("bench: tidy the config")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 2, found)
        text = "\n".join(found)
        self.assertIn("bench/main_processor/configuration/robot.toml: "
                      "changes commissioned at robot.commissioned from false "
                      "to true", text)
        self.assertIn("motor.toml: changes a CAN id: motors.drive.can_id "
                      "from 1 to 7", text)

        # Removing or flipping commissioned back to false also fails.
        self.restart()
        self.put("bench/main_processor/configuration/robot.toml", "[robot]\n")
        self.commit("bench: remove commissioned")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("removes commissioned = false at robot.commissioned",
                      found[0])

    # REQ-DEV-33, RULES.md 4
    def test_trailer_covers_only_its_own_commit(self):
        self.edit_configs("bench/main_processor/configuration")
        self.commit("bench: commission at the robot",
                    "Commissioned-By: A Person")
        self.assertEqual(check_commissioning.check(self.base), [])
        # A later commit without the trailer is still checked.
        self.put("bench/main_processor/configuration/subsystems/motor.toml",
                 MOTOR.replace("= 1", "= 8"))
        self.commit("bench: renumber")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("changes a CAN id: motors.drive.can_id from 7 to 8",
                      found[0])

    # REQ-DEV-33, RULES.md 4: every spelling the TOML parser accepts is seen.
    def test_dotted_inline_quoted_and_commented_keys_fail(self):
        config = "bench/main_processor/configuration/extra.toml"
        cases = (
            ("robot.commissioned = true", "sets commissioned = true"),
            ("commissioned=true", "sets commissioned = true"),
            ("\"commissioned\" = true  # at the robot",
             "sets commissioned = true"),
            ("drive = { type = \"TalonFX\", can_id = 3 }", "sets a CAN id"),
            ("'can_id' = 3", "sets a CAN id"),
            ("motors.drive.can_id=3 # moved", "sets a CAN id"),
            ("bus = \"Shooter\"", "sets a CAN bus"),
            ("bus=\"canivore\"", "sets a CAN bus"),
            ("motors.drive.bus = \"Shooter\" # moved", "sets a CAN bus"),
            ("drive = { type = \"TalonFX\", bus = \"Shooter\" }",
             "sets a CAN bus"),
            ("\"bus\" = \"Shooter\"", "sets a CAN bus"),
            ("'bus' = \"Shooter\"", "sets a CAN bus"),
            ("[[motors]]\ncan_id = 3", "sets a CAN id: motors[0].can_id"),
        )
        for line, expected in cases:
            with self.subTest(line=line):
                self.restart()
                self.put(config, f"{line}\n")
                self.commit("bench: respell")
                found = check_commissioning.check(self.base)
                self.assertIn(expected, "\n".join(found), found)

    # REQ-DEV-33, RULES.md 4: moving a device to another CAN bus changes its
    # physical address without touching can_id, including adding/removing bus.
    def test_can_bus_add_change_remove_and_merge_fail(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        # Adding bus moves the device off the default "rio" bus.
        self.put(motor, MOTOR + "bus = \"Shooter\"\n")
        self.commit("bench: add bus")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("motor.toml: sets a CAN bus: motors.drive.bus = "
                      "\"Shooter\"", found[0])

        # Changing bus between two values reports the change.
        before = self.head()
        self.put(motor, MOTOR + "bus = \"rio\"\n")
        self.commit("bench: move bus")
        found = check_commissioning.check(before)
        self.assertEqual(len(found), 1, found)
        self.assertIn("motor.toml: changes a CAN bus: motors.drive.bus from "
                      "\"Shooter\" to \"rio\"", found[0])

        # Removing bus falls back to default "rio" and still fails.
        before = self.head()
        self.put(motor, MOTOR)
        self.commit("bench: remove bus")
        found = check_commissioning.check(before)
        self.assertEqual(len(found), 1, found)
        self.assertIn("motor.toml: removes a CAN bus: motors.drive.bus = "
                      "\"rio\"", found[0])

        # A bus edit introduced during merge resolution is caught too.
        before = self.head()
        self.branch_and_merge(
            lambda: self.put("bench/main_processor/configuration/side.toml",
                             "b = 2\n"),
            lambda: self.put(motor, MOTOR + "bus = \"canivore\"\n"))
        merge = self.head()[:12]
        found = check_commissioning.check(before)
        self.assertEqual(found, [
            f"{merge} {motor}: sets a CAN bus: motors.drive.bus = "
            "\"canivore\""], found)

    # REQ-DEV-33, RULES.md 4: TOML basic-string unicode escapes in double-quoted
    # keys decode before key matching, both when added and when removed.
    def test_unicode_escaped_quoted_keys_fail(self):
        config = "bench/main_processor/configuration/extra.toml"
        cases = (
            (r'"\u0063an_id" = 5', "sets a CAN id"),
            (r'"\U00000063an_id" = 6', "sets a CAN id"),
            (r'"\u0063an\u005Fid" = 7', "sets a CAN id"),
            (r'motors.drive."\u0063an_id" = 8', "sets a CAN id"),
            (r'"\u0063ommissioned" = true', "sets commissioned = true"),
            (r'"\U00000063ommissioned" = true', "sets commissioned = true"),
            (r'robot = { "\u0063ommissioned" = true }',
             "sets commissioned = true"),
            (r'"\u0062us" = "canivore"', "sets a CAN bus"),
            (r'"\U00000062us" = "rio"', "sets a CAN bus"),
            (r'drive = { type = "TalonFX", "\u0062us" = "Shooter" }',
             "sets a CAN bus"),
        )
        for line, expected in cases:
            with self.subTest(line=line):
                self.restart()
                self.put(config, f"{line}\n")
                self.commit("bench: unicode escape key")
                found = check_commissioning.check(self.base)
                self.assertIn(expected, "\n".join(found), found)

        # Removing a unicode-escaped can_id or bus key is also caught.
        for line, expected in (
            (r'"\u0063an_id" = 5', "removes a CAN id"),
            (r'"\u0062us" = "canivore"', "removes a CAN bus"),
        ):
            with self.subTest(remove=line):
                self.restart()
                self.put(config, f"{line}\n")
                self.commit("bench: seed", "Commissioned-By: A Person")
                before = self.head()
                self.put(config, "ok = 1\n")
                self.commit("bench: remove escaped key")
                found = check_commissioning.check(before)
                self.assertIn(expected, "\n".join(found), found)

    # REQ-DEV-33, RULES.md 4: single-quoted literal keys do not process TOML
    # escapes and escaped backslashes stay literal (valid TOML, unrelated keys).
    def test_literal_single_quoted_escapes_pass(self):
        self.put(
            "bench/main_processor/configuration/robot.toml",
            ROBOT
            + r"'\u0063an_id' = 5" + "\n"
            + r"'\u0062us' = 'canivore'" + "\n"
            + r"'\u0063ommissioned' = true" + "\n"
            + "[other]\n"
            + r'"\\u0063an_id" = 5' + "\n",
        )
        self.commit("bench: literal escapes")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: a comment, string value or unrelated key naming
    # a guarded word is not a guarded key.
    def test_comment_string_and_unrelated_keys_pass(self):
        self.put("bench/main_processor/configuration/robot.toml",
                 ROBOT + "# set commissioned = true or bus = \"Shooter\"\n"
                 "note = \"can_id = 3, bus = Shooter\"\n"
                 "can_bus = \"rio\"\n"
                 "bus_name = \"Shooter\"\n"
                 "can_bus_count = 2\n"
                 "[subsystems.bus]\n")
        self.commit("bench: comment and unrelated keys")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: the developer's git configuration changes nothing.
    def test_no_prefix_diff_config_still_fails(self):
        self.git("config", "diff.noprefix", "true")
        self.edit_configs("bench/main_processor/configuration")
        self.commit("bench: tidy the config")
        self.assertEqual(len(check_commissioning.check(self.base)), 2)

    # REQ-DEV-33, RULES.md 4: git quotes a path with a non-ASCII byte and
    # tab-terminates one with a space; neither hides the config.
    def test_config_path_git_quotes_or_tab_terminates_fails(self):
        for root in ("bench/main_processor/configuración", "bench/robot two"):
            with self.subTest(root=root):
                self.put(f"{root}/motor.toml", MOTOR)
                self.commit("bench: add")
                before = self.head()
                self.put(f"{root}/motor.toml", MOTOR.replace("= 1", "= 7"))
                self.commit("bench: renumber")
                found = check_commissioning.check(before)
                self.assertEqual(len(found), 1, found)
                self.assertIn(f" {root}/motor.toml: ", found[0])

    # REQ-DEV-33, RULES.md 4: a gitattributes `-diff` (binary) mark, which
    # the same commit can add, does not hide a changed line.
    def test_config_marked_binary_still_fails(self):
        self.put(".gitattributes", "*.toml -diff\n")
        self.edit_configs("bench/main_processor/configuration")
        self.commit("bench: tidy the config")
        self.assertEqual(len(check_commissioning.check(self.base)), 2)

    def branch_and_merge(self, side_edit, resolve=None):
        """Commits side_edit on a branch and an unrelated change here, then
        merges the branch; resolve() edits the merge result before its
        commit. Returns the branch's commit."""
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "side")
        side_edit()
        self.commit("side: change")
        side = self.head()
        self.git("checkout", "-q", here)
        self.put("bench/main_processor/configuration/notes.toml", "a = 1\n")
        self.commit("bench: notes")
        self.git("merge", "-q", "--no-ff", "--no-commit", "side")
        if resolve:
            resolve()
        self.commit("merge side")
        return side

    # REQ-DEV-33, RULES.md 4: a CAN id written while resolving a merge, in
    # neither parent, is the merge's own change.
    def test_can_id_added_by_a_merge_resolution_fails(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        self.branch_and_merge(
            lambda: self.put("bench/main_processor/configuration/side.toml",
                             "b = 2\n"),
            lambda: self.put(motor, MOTOR.replace("= 1", "= 9")))
        merge = self.head()[:12]
        found = check_commissioning.check(self.base)
        self.assertEqual(found, [
            f"{merge} {motor}: changes a CAN id: motors.drive.can_id from "
            "1 to 9"], found)

    # REQ-DEV-33, RULES.md 4: a clean merge repeats no finding; the merged
    # branch's own commit is what is checked.
    def test_clean_merge_reports_only_the_branch_commit(self):
        side = self.branch_and_merge(
            lambda: self.edit_configs("bench/main_processor/configuration"))
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 2, found)
        for line in found:
            self.assertTrue(line.startswith(side[:12]), found)

    def merge_keeps_the_old_id(self, merge_main_into_branch):
        """A person renumbers a motor here (with the trailer) after branch
        `old` forked; a merge of the two keeps `old`'s copy of the file.
        Returns (the person's commit, the merge, the config)."""
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "old")
        self.put("bench/main_processor/configuration/side.toml", "b = 2\n")
        self.commit("old: unrelated")
        self.git("checkout", "-q", here)
        self.put(motor, MOTOR.replace("= 1", "= 5"))
        self.commit("bench: renumber at the robot",
                    "Commissioned-By: A Person")
        person = self.head()
        if merge_main_into_branch:
            self.git("checkout", "-q", "old")
            self.git("merge", "-q", "--no-commit", here)
            self.git("checkout", "HEAD", "--", motor)
        else:
            self.git("checkout", "-q", "-b", "feature")
            self.git("merge", "-q", "--no-ff", "--no-commit", "old")
            self.git("checkout", "old", "--", motor)
        self.commit("merge")
        return person, self.head()[:12], motor

    # REQ-DEV-33, RULES.md 4: a merge that takes a branch's stale copy of a
    # config reverts a person's CAN id; the revert is the merge's change.
    def test_merge_reverting_a_commissioned_can_id_fails(self):
        for main_into_branch in (False, True):
            with self.subTest(merge_main_into_branch=main_into_branch):
                self.restart()
                person, merge, motor = self.merge_keeps_the_old_id(
                    main_into_branch)
                found = check_commissioning.check(person)
                self.assertEqual(found, [
                    f"{merge} {motor}: changes a CAN id: motors.drive.can_id "
                    "from 5 to 1"], found)

    # REQ-DEV-33, RULES.md 4: a `-merge` attribute committed on the branch
    # (a .gitattributes, which nothing else checks) does not hide a reverted id.
    def test_merge_attribute_does_not_hide_a_reverted_can_id(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "f")
        self.put(".gitattributes", "*.toml -merge\n")
        self.put(motor, MOTOR.replace("TalonFX", "Kraken"))
        self.commit("f: attributes and a type")
        self.git("checkout", "-q", here)
        self.put(motor, MOTOR.replace("= 1", "= 5"))
        self.commit("bench: renumber at the robot",
                    "Commissioned-By: A Person")
        person = self.head()
        self.git("checkout", "-q", "f")
        # Conflicts: the file merges as binary.
        self.git("merge", "-q", "--no-commit", here, check=False)
        self.git("checkout", "--ours", "--", motor)
        self.commit("merge")
        found = check_commissioning.check(person)
        self.assertIn("changes a CAN id: motors.drive.can_id from 5 to 1",
                      "\n".join(found))

    # REQ-DEV-33, RULES.md 4: resolving a merge conflict where both parents
    # changed the same CAN id requires human commissioning sign-off.
    def test_merge_conflict_on_can_id_fails(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "side")
        self.put(motor, MOTOR.replace("= 1", "= 6"))
        self.commit("side: renumber", "Commissioned-By: A Person")
        self.git("checkout", "-q", here)
        self.put(motor, MOTOR.replace("= 1", "= 5"))
        self.commit("main: renumber", "Commissioned-By: A Person")
        person = self.head()
        self.git("merge", "-q", "--no-commit", "side", check=False)
        self.put(motor, MOTOR.replace("= 1", "= 5"))
        self.commit("merge picking main")
        found = check_commissioning.check(person)
        self.assertEqual(len(found), 1, found)
        self.assertIn("resolves a merge conflict on a CAN id", found[0])

    # REQ-DEV-33, RULES.md 4: .git/info/attributes applies whatever the
    # attribute source, so a rule there fails the check closed.
    def test_local_info_attributes_fail_closed(self):
        info = os.path.join(self.repo, ".git", "info", "attributes")
        os.makedirs(os.path.dirname(info), exist_ok=True)
        with open(info, "w", encoding="utf-8") as f:
            f.write("# a comment is fine\n*.toml -merge\n")
        with mock.patch("sys.stderr", new_callable=io.StringIO) as err:
            self.assertEqual(check_commissioning.main(["--base", self.base]),
                             2)
        self.assertIn("info/attributes sets attributes", err.getvalue())

    # REQ-DEV-33, RULES.md 4: a git without --attr-source fails closed.
    def test_merge_under_a_git_without_remerge_diff_fails_closed(self):
        self.branch_and_merge(
            lambda: self.put("bench/main_processor/configuration/side.toml",
                             "b = 2\n"))
        real = check_commissioning.git

        def old_git(*args):
            return "git version 2.35.8\n" if args == ("version",) else real(
                *args)

        with mock.patch.object(check_commissioning, "git", old_git), \
                mock.patch("sys.stderr", new_callable=io.StringIO) as err:
            self.assertEqual(check_commissioning.main(["--base", self.base]),
                             2)
        self.assertIn("needs git 2.40 or later", err.getvalue())

    # REQ-DEV-33, RULES.md 4: git cannot re-merge an octopus merge, so one
    # that changes a robot config is reported rather than skipped.
    def test_octopus_merge_changing_a_config_fails(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        here = self.current_branch()
        for name in ("a", "b"):
            self.git("checkout", "-q", "-b", name, here)
            self.put(f"bench/main_processor/configuration/{name}.toml",
                     "x = 1\n")
            self.commit(name)
        self.git("checkout", "-q", here)
        self.git("merge", "-q", "--no-ff", "--no-commit", "a", "b")
        self.put(motor, MOTOR.replace("= 1", "= 9"))
        self.commit("merge a and b")
        merge = self.head()[:12]
        found = check_commissioning.check(self.base)
        self.assertTrue(found, found)
        self.assertTrue(all(line.startswith(merge) for line in found), found)
        self.assertIn(motor, "\n".join(found))

    def criss_cross(self, edit_a, edit_b):
        """Branches `a` and `b` each commit a note, merge each other's first
        commit (so they have two merge bases), then run edit_a on `a` and
        edit_b on `b`; `b` is then merged into `a`. Returns the merge."""
        directory = "bench/main_processor/configuration"
        here = self.current_branch()
        firsts = {}
        for name in ("a", "b"):
            self.git("checkout", "-q", "-b", name, here)
            self.put(f"{directory}/{name}.toml", "x = 1\n")
            self.commit(f"{name}: note")
            firsts[name] = self.head()
        for name, other in (("a", "b"), ("b", "a")):
            self.git("checkout", "-q", name)
            self.git("merge", "-q", "--no-ff", "-m", f"merge {other}",
                     firsts[other])
        edit_b()
        self.git("checkout", "-q", "a")
        edit_a()
        self.assertEqual(
            len(self.git("merge-base", "--all", "a", "b").splitlines()), 2)
        self.git("merge", "-q", "--no-ff", "-m", "merge b", "b")
        return self.head()[:12]

    # REQ-DEV-33, RULES.md 4: a criss-cross merge (two merge bases) is
    # compared with every parent, so a guarded key it takes from one side
    # where the sides differ is the merge's own change, whichever side.
    def test_criss_cross_merge_differing_from_a_parent_fails(self):
        directory = "bench/main_processor/configuration"
        robot = f"{directory}/robot.toml"
        motor = f"{directory}/subsystems/motor.toml"

        def commission():
            self.put(robot, "[robot]\ncommissioned = true\n")
            self.commit("a: commission at the robot",
                        "Commissioned-By: A Person")

        def renumber():
            self.put(motor, MOTOR.replace("= 1", "= 5"))
            self.commit("b: renumber at the robot",
                        "Commissioned-By: A Person")

        def unrelated(side):
            def edit():
                self.put(f"{directory}/{side}2.toml", "y = 2\n")
                self.commit(f"{side}: unrelated")
            return edit

        # The first parent's commissioned = true, against the second's false.
        merge = self.criss_cross(commission, unrelated("b"))
        self.assertEqual(check_commissioning.check(self.base), [
            f"{merge} {robot}: changes commissioned at robot.commissioned "
            "from false to true"])

        # The second parent's CAN id, against the first's.
        self.restart()
        merge = self.criss_cross(unrelated("a"), renumber)
        self.assertEqual(check_commissioning.check(self.base), [
            f"{merge} {motor}: changes a CAN id: motors.drive.can_id "
            "from 1 to 5"])

        # A config the sides changed outside its guarded keys passes.
        self.restart()

        def retype():
            self.put(motor, MOTOR.replace("TalonFX", "Kraken"))
            self.commit("a: retype")

        self.criss_cross(retype, unrelated("b"))
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: an unrelated-history merge (no merge base) is
    # compared with every parent, so the configs it brings in are its own.
    def test_unrelated_history_merge_bringing_in_a_config_fails(self):
        directory = "bench/main_processor/configuration"
        motor = f"{directory}/subsystems/motor.toml"
        here = self.current_branch()

        def merge_orphan(files):
            """Merges a person's root commit holding this branch's files
            with `files` written over them."""
            self.git("checkout", "-q", "--orphan", "other")
            for path, text in files.items():
                self.put(path, text)
            self.commit("other: root", "Commissioned-By: A Person")
            self.git("checkout", "-q", here)
            # An add/add conflict on motor.toml.
            self.git("merge", "-q", "--no-ff", "--no-commit",
                     "--allow-unrelated-histories", "other", check=False)
            self.git("checkout", "other", "--", ".")
            self.commit("merge other")
            return self.head()[:12]

        second = f"{directory}/second.toml"
        merge = merge_orphan({second: "[robot]\ncommissioned = true\n"})
        self.assertEqual(check_commissioning.check(self.base), [
            f"{merge} {second}: sets commissioned = true at "
            "robot.commissioned"])

        self.restart()
        merge = merge_orphan({motor: MOTOR.replace("= 1", "= 7")})
        self.assertEqual(check_commissioning.check(self.base), [
            f"{merge} {motor}: changes a CAN id: motors.drive.can_id "
            "from 1 to 7"])

        self.restart()
        merge_orphan({f"{directory}/notes.toml": "x = 1\n"})
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: parents of a two-parent merge that changed a
    # CAN id to the same value did not change it differently, so the merge
    # adds nothing; each parent's own commit is what is checked.
    def test_merge_of_the_same_can_id_change_reports_only_the_parents(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "side")
        self.put(motor, MOTOR.replace("= 1", "= 5"))
        self.commit("side: renumber")
        side = self.head()[:12]
        self.git("checkout", "-q", here)
        self.put(motor, "# same id\n" + MOTOR.replace("= 1", "= 5"))
        self.commit("main: renumber")
        main = self.head()[:12]
        self.git("merge", "-q", "--no-ff", "-m", "merge side", "side")
        found = check_commissioning.check(self.base)
        self.assertEqual(sorted(line.split()[0] for line in found),
                         sorted([side, main]), found)

    # REQ-DEV-33, RULES.md 4: examples carry placeholder ids.
    def test_example_config_passes(self):
        self.edit_configs("examples/robot")
        self.commit("examples: renumber the placeholder")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: multiline strings inside inline tables cannot
    # hide bus or can_id additions or later edits.
    def test_multiline_string_in_inline_table_hiding_can_id_and_bus_fails(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        body = (
            "[subsystems.a.motors]\n"
            'lead = {type = """\n'
            'TalonFX""", bus = "Drive", can_id = 7}\n'
        )
        self.put(motor, body)
        self.commit("bench: add multiline inline table motor")
        found = check_commissioning.check(self.base)
        text = "\n".join(found)
        self.assertIn("subsystems.a.motors.lead.bus", text, found)
        self.assertIn("subsystems.a.motors.lead.can_id", text, found)

        # Once present, editing bus or can_id on line 2 must also fail.
        self.restart()
        self.put(motor, body)
        self.commit("bench: seed multiline inline table",
                    "Commissioned-By: A Person")
        before = self.head()
        self.put(motor, body.replace("can_id = 7", "can_id = 9"))
        self.commit("bench: edit line 2 can_id")
        found = check_commissioning.check(before)
        self.assertIn("subsystems.a.motors.lead.can_id", "\n".join(found),
                      found)

    # REQ-DEV-33, RULES.md 4: single-line triple-quoted strings inside inline
    # tables cannot hide bus or can_id keys.
    def test_single_line_triple_quoted_strings_in_inline_table_fail(self):
        config = "bench/main_processor/configuration/extra.toml"
        for line in (
            "lead = {note='''it's''', bus = \"Drive\", can_id = 7}",
            'lead = {note="""a"b""", bus = "Shooter", can_id = 8}',
        ):
            with self.subTest(line=line):
                self.restart()
                self.put(config, f"[motors]\n{line}\n")
                self.commit("bench: triple-quoted inline table")
                found = check_commissioning.check(self.base)
                text = "\n".join(found)
                self.assertIn("motors.lead.bus", text, found)
                self.assertIn("motors.lead.can_id", text, found)

    # REQ-DEV-33, RULES.md 4: changing include or subsystem config pointers
    # re-points device configs and must fail; unrelated [teleop.defaults] passes.
    def test_changing_include_or_subsystem_paths_fails(self):
        robot = "bench/main_processor/configuration/robot.toml"
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        base_manifest = (
            'include = "base.toml"\n'
            + ROBOT
            + '\n[[subsystems]]\nname = "arm"\npath = "subsystems/arm.toml"\n'
            + 'defaults = "shared/arm_defaults.toml"\n'
            + '\n[[subsystems]]\nname = "wrist"\npath = "subsystems/wrist.toml"\n'
        )
        self.put(robot, base_manifest)
        self.put(motor,
                 '[subsystem]\nname = "motor"\ndefaults = "shared/d.toml"\n'
                 + MOTOR)
        self.commit("bench: seed manifest", "Commissioned-By: A Person")
        seeded = self.head()

        cases = (
            ("change include", robot,
             base_manifest.replace('"base.toml"', '"other.toml"'), "include"),
            ("remove include", robot,
             base_manifest.replace('include = "base.toml"\n', ""), "include"),
            ("change subsystem path", robot,
             base_manifest.replace('"subsystems/arm.toml"',
                                   '"subsystems/arm_alt.toml"'),
             "subsystems[arm].path"),
            ("change subsystem defaults", robot,
             base_manifest.replace('"shared/arm_defaults.toml"',
                                   '"shared/other.toml"'),
             "subsystems[arm].defaults"),
            ("swap subsystem names", robot,
             base_manifest.replace('name = "arm"', 'name = "__tmp__"')
                          .replace('name = "wrist"', 'name = "arm"')
                          .replace('name = "__tmp__"', 'name = "wrist"'),
             "subsystems[arm].path"),
            ("change [subsystem] defaults", motor,
             '[subsystem]\nname = "motor"\ndefaults = "shared/alt.toml"\n'
             + MOTOR,
             "subsystem.defaults"),
        )
        for label, target, content, expected in cases:
            with self.subTest(case=label):
                self.git("reset", "--hard", seeded)
                self.put(target, content)
                self.commit(f"bench: {label}")
                found = check_commissioning.check(seeded)
                self.assertIn(expected, "\n".join(found), found)

        # Unrelated [teleop.defaults] table is not a config pointer.
        self.git("reset", "--hard", seeded)
        self.put("bench/main_processor/configuration/subsystems/teleop.toml",
                 '[subsystem]\nname = "teleop"\n'
                 '[teleop.defaults]\ndeadband = 0.05\n')
        self.commit("bench: add teleop defaults")
        self.assertEqual(check_commissioning.check(seeded), [])

    # REQ-DEV-33, RULES.md 4: once a person's commit points a config at a
    # file without the .toml suffix (which config load refuses), a later
    # agent commit editing a CAN id or `commissioned` there still fails, and
    # so does making it unparseable.
    def test_pointed_at_file_of_any_extension_is_guarded(self):
        directory = "bench/main_processor/configuration"
        robot = f"{directory}/robot.toml"
        conf = f"{directory}/subsystems/motor.conf"
        inc = f"{directory}/base.inc"
        self.put(robot, 'include = "base.inc"\n\n[[subsystems]]\n'
                 'name = "motor"\npath = "subsystems/motor.conf"\n')
        self.put(inc, ROBOT)
        self.put(conf, '[subsystem]\nname = "motor"\n' + MOTOR)
        self.commit("bench: point at .conf and .inc files",
                    "Commissioned-By: A Person")
        seeded = self.head()

        cases = (
            ("a CAN id in a .conf subsystem file", conf,
             '[subsystem]\nname = "motor"\n' + MOTOR.replace("= 1", "= 4"),
             "motor.conf: changes a CAN id: motors.drive.can_id from 1 to 4"),
            ("commissioned in an included .inc", inc,
             "[robot]\ncommissioned = true\n",
             "base.inc: changes commissioned at robot.commissioned from "
             "false to true"),
            ("an unparseable .conf", conf, "can_id = = 4\n",
             "motor.conf: invalid TOML"),
        )
        for label, target, content, expected in cases:
            with self.subTest(case=label):
                self.git("reset", "--hard", seeded)
                self.put(target, content)
                self.commit(f"bench: edit {label}")
                found = check_commissioning.check(seeded)
                self.assertEqual(len(found), 1, found)
                self.assertIn(expected, found[0])

    # REQ-DEV-33, RULES.md 4: the robot launches whatever its configs
    # reach, so a file under an exempt directory that a robot config points
    # at, directly, through another reached file or through a symlink, is a
    # robot config: an edit to its CAN id fails, even one meant only for
    # the example, and so does re-pointing a symlink on the way.
    def test_exempt_file_a_robot_config_points_at_is_guarded(self):
        robot = "bench/main_processor/configuration/robot.toml"
        up = "../../../examples/"
        motor = "examples/robot/subsystems/motor.toml"
        hop = "examples/robot/subsystems/hop.toml"
        cases = (
            ("one hop", "robot/subsystems/motor.toml", {}, ()),
            ("two hops", "robot/subsystems/hop.toml",
             {hop: '[subsystem]\nname = "motor"\ndefaults = "motor.toml"\n'},
             ()),
            ("a file symlink", "robot/subsystems/link.toml", {},
             (("examples/robot/subsystems/link.toml", "motor.toml"),)),
            ("a directory symlink", "linked/subsystems/motor.toml", {},
             (("examples/linked", "robot"),)),
        )
        for label, pointer, files, links in cases:
            with self.subTest(case=label):
                self.restart()
                self.put(robot, ROBOT + '\n[[subsystems]]\nname = "motor"\n'
                         f'path = "{up}{pointer}"\n')
                for path, text in files.items():
                    self.put(path, text)
                for link, target in links:
                    os.symlink(target, os.path.join(self.repo, link))
                self.commit("bench: use the example motor",
                            "Commissioned-By: A Person")
                seeded = self.head()
                self.put(motor, MOTOR.replace("= 1", "= 4"))
                self.commit("examples: renumber")
                found = check_commissioning.check(seeded)
                self.assertEqual(len(found), 1, found)
                self.assertIn(f"{motor}: changes a CAN id: motors.drive.can_id"
                              " from 1 to 4", found[0])
                for link, _ in links:
                    self.git("reset", "-q", "--hard", seeded)
                    os.remove(os.path.join(self.repo, link))
                    os.symlink("elsewhere", os.path.join(self.repo, link))
                    self.commit("examples: re-point the link")
                    found = check_commissioning.check(seeded)
                    self.assertTrue(found)
                    for line in found:
                        self.assertIn(f"{link}: non-regular file mode 120000",
                                      line)

        # The pointer and the edit in one push, without a trailer: each
        # commit fails, the edit whether it comes with the pointer or after.
        for together in (True, False):
            with self.subTest(pointer_with_the_edit=together):
                self.restart()
                self.put(robot, ROBOT + '\n[[subsystems]]\nname = "motor"\n'
                         f'path = "{up}robot/subsystems/motor.toml"\n')
                if not together:
                    self.commit("bench: use the example motor")
                self.put(motor, MOTOR.replace("= 1", "= 4"))
                self.commit("examples: renumber")
                found = check_commissioning.check(self.base)
                self.assertEqual(len(found), 2, found)
                self.assertIn(f"{robot}: sets a subsystem config pointer",
                              "\n".join(found))
                self.assertIn(f"{motor}: changes a CAN id", "\n".join(found))

    # REQ-DEV-33, RULES.md 4: a config the launcher opens through a symlink
    # (a `robot.toml` file symlink, or a directory symlink whose `*.toml`
    # files are configs by their linked path) is the file it leads to: once
    # a person committed the link, an edit to that file, whatever its name
    # and wherever it lies, still fails.
    def test_file_a_symlinked_config_leads_to_is_guarded(self):
        cases = (
            ("a robot.toml file symlink",
             (("bench/main_processor/configuration/live.toml",
               "../../../secret/robot.real"),),
             "secret/robot.real", ROBOT),
            ("a directory symlink to an example",
             (("bench/main_processor/live", "../../examples/robot"),),
             "examples/robot/subsystems/motor.toml", MOTOR),
            ("a directory symlink through another",
             (("bench/main_processor/live", "../../examples/hop"),
              ("examples/hop", "robot")),
             "examples/robot/robot.toml", ROBOT),
        )
        for label, links, target, text in cases:
            with self.subTest(case=label):
                self.restart()
                self.put("secret/robot.real", ROBOT)
                for link, to in links:
                    full = os.path.join(self.repo, link)
                    os.makedirs(os.path.dirname(full), exist_ok=True)
                    os.symlink(to, full)
                self.commit("bench: link the config", "Commissioned-By: A")
                seeded = self.head()
                self.put(target, text.replace("= false", "= true")
                         .replace("= 1", "= 4"))
                self.commit("bench: edit the linked config")
                found = check_commissioning.check(seeded)
                self.assertEqual(len(found), 1, found)
                self.assertIn(f" {target}: changes", found[0])

    # REQ-DEV-33: a file no config points at is not a config, whatever it
    # says, so notes and scripts beside a config may mention CAN ids.
    def test_file_no_config_points_at_passes(self):
        directory = "bench/main_processor/configuration"
        self.put(f"{directory}/NOTES.md", "Set can_id = 3 at the robot.\n")
        self.put(f"{directory}/spare.conf", "commissioned = true\ncan_id = 3\n")
        self.commit("bench: notes")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: swapping two device table headers remaps physical
    # CAN ids/buses without touching any can_id or bus line.
    def test_swapping_device_table_headers_fails(self):
        config = "bench/main_processor/configuration/subsystems/motor.toml"
        original = (
            "[subsystems.a.motors.lead]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
            'bus = "Drive"\n\n'
            "[subsystems.a.motors.follower]\n"
            'type = "TalonFX"\n'
            "can_id = 2\n"
            'bus = "Drive"\n'
        )
        self.put(config, original)
        self.commit("bench: seed two motors", "Commissioned-By: A Person")
        seeded = self.head()

        swapped = (
            "[subsystems.a.motors.follower]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
            'bus = "Drive"\n\n'
            "[subsystems.a.motors.lead]\n"
            'type = "TalonFX"\n'
            "can_id = 2\n"
            'bus = "Drive"\n'
        )
        self.put(config, swapped)
        self.commit("bench: swap table headers")
        found = check_commissioning.check(seeded)
        text = "\n".join(found)
        self.assertIn("subsystems.a.motors.lead.can_id from 1 to 2", text,
                      found)
        self.assertIn("subsystems.a.motors.follower.can_id from 2 to 1", text,
                      found)

        # Same can_id on different buses (explicit vs default) swapped fails too.
        self.restart()
        bus_orig = (
            "[subsystems.a.motors.lead]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
            'bus = "Drive"\n\n'
            "[subsystems.a.motors.follower]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
        )
        self.put(config, bus_orig)
        self.commit("bench: seed two buses", "Commissioned-By: A Person")
        seeded_bus = self.head()
        bus_swap = (
            "[subsystems.a.motors.follower]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
            'bus = "Drive"\n\n'
            "[subsystems.a.motors.lead]\n"
            'type = "TalonFX"\n'
            "can_id = 1\n"
        )
        self.put(config, bus_swap)
        self.commit("bench: swap bus headers")
        found = check_commissioning.check(seeded_bus)
        text = "\n".join(found)
        self.assertIn("removes a CAN bus: subsystems.a.motors.lead.bus", text,
                      found)
        self.assertIn("sets a CAN bus: subsystems.a.motors.follower.bus", text,
                      found)

    # REQ-DEV-33, RULES.md 4: unparseable TOML, invalid UTF-8, or a symlink in
    # a robot config fails closed naming the file.
    def test_invalid_toml_and_symlink_fail_closed(self):
        config = "bench/main_processor/configuration/robot.toml"
        for label, raw in (
            ("unclosed header", b"[motors.drive\ncan_id = 1\n"),
            ("invalid escape", b'"\\uD800" = 1\n'),
            ("unknown escape", b'"\\q" = 1\n'),
            ("invalid utf-8", b"\xff\xfe[robot]\n"),
        ):
            with self.subTest(case=label):
                self.restart()
                full = os.path.join(self.repo, config)
                with open(full, "wb") as f:
                    f.write(raw)
                self.commit(f"bench: broken {label}")
                found = check_commissioning.check(self.base)
                self.assertTrue(found, label)
                self.assertIn(config, found[0])
                self.assertIn("invalid TOML", found[0])

        # Symlinked .toml fails closed (could point to an exempt directory).
        self.restart()
        link = os.path.join(self.repo,
                            "bench/main_processor/configuration/link.toml")
        os.symlink("../../../examples/robot/robot.toml", link)
        self.commit("bench: symlink config")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("non-regular file mode 120000", found[0])

        # Invalid TOML under an exempt directory still passes.
        self.restart()
        self.put("examples/robot/robot.toml", "[broken\n")
        self.commit("examples: broken")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: uppercase/mixed-case .toml extensions are checked,
    # while EXEMPT_DIRECTORIES stay exact-case so exemptions are not widened.
    def test_case_insensitive_toml_extensions_fail(self):
        # Use filenames that do not case-collide with setUp()'s robot.toml or
        # examples/ directory so the test exercises genuine uppercase/mixed
        # paths on case-insensitive filesystems (macOS APFS) as well as Linux.
        for rel in (
            "bench/main_processor/configuration/EXTRA.TOML",
            "bench/main_processor/configuration/Motor.Toml",
            "TESTS/robot/Config.TOML",
            "FIXTURES/robot/Config.TOML",
        ):
            with self.subTest(path=rel):
                self.restart()
                self.put(rel, "[robot]\ncommissioned = true\n")
                self.commit(f"bench: add {rel}")
                found = check_commissioning.check(self.base)
                self.assertEqual(len(found), 1, found)
                self.assertIn(f" {rel}: sets commissioned = true", found[0])

        # Verify uppercase EXAMPLES/ is not exempted (remove lowercase
        # examples/ first so macOS APFS creates a real uppercase directory).
        self.restart()
        self.git("rm", "-rq", "examples")
        self.commit("remove lowercase examples fixture")
        no_examples_base = self.head()
        upper_ex = "EXAMPLES/robot/extra.toml"
        self.put(upper_ex, "[robot]\ncommissioned = true\n")
        self.commit(f"bench: add {upper_ex}")
        found = check_commissioning.check(no_examples_base)
        self.assertEqual(len(found), 1, found)
        self.assertIn(f" {upper_ex}: sets commissioned = true", found[0])

        # Editing a CAN id in a mixed-case .Toml file fails too.
        self.restart()
        mixed = "bench/main_processor/configuration/subsystems/Drive.Toml"
        self.put(mixed, MOTOR)
        self.commit("bench: seed mixed-case config",
                    "Commissioned-By: A Person")
        seeded = self.head()
        self.put(mixed, MOTOR.replace("= 1", "= 9"))
        self.commit("bench: edit mixed-case can_id")
        found = check_commissioning.check(seeded)
        self.assertEqual(len(found), 1, found)
        self.assertIn(f" {mixed}: changes a CAN id: motors.drive.can_id "
                      "from 1 to 9", found[0])

        # Exact-case exempt directory with uppercase .TOML still passes.
        self.restart()
        self.put("examples/robot/EXTRA.TOML", "[robot]\ncommissioned = true\n")
        self.commit("examples: uppercase config")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: any non-exempt symlink (including a directory
    # symlink with no .toml suffix) fails closed; exempt symlinks pass.
    def test_non_exempt_directory_symlink_fails_closed(self):
        # Adding a non-exempt directory symlink without a .toml suffix fails.
        link_rel = "robot/subsystems"
        link_full = os.path.join(self.repo, link_rel)
        os.makedirs(os.path.dirname(link_full), exist_ok=True)
        os.symlink("../examples/robot/subsystems", link_full)
        self.commit("robot: symlink subsystems directory")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn(f" {link_rel}: non-regular file mode 120000", found[0])

        # Replacing a non-exempt symlink with a regular non-TOML file fails
        # closed on the parent symlink without parsing the regular file as TOML.
        self.restart()
        link_full = os.path.join(self.repo, link_rel)
        os.makedirs(os.path.dirname(link_full), exist_ok=True)
        os.symlink("../examples/robot/subsystems", link_full)
        self.commit("robot: seed symlink", "Commissioned-By: A Person")
        seeded = self.head()
        os.unlink(link_full)
        self.put(link_rel, "not valid toml = = =\n")
        self.commit("robot: replace symlink with regular file")
        found = check_commissioning.check(seeded)
        self.assertEqual(len(found), 1, found)
        self.assertIn(f" {link_rel}: non-regular file mode 120000 (parent)",
                      found[0])

        # Introducing a non-exempt directory symlink in a merge fails closed.
        self.restart()

        def add_merge_symlink():
            target = os.path.join(self.repo, "robot/subsystems")
            os.makedirs(os.path.dirname(target), exist_ok=True)
            os.symlink("../examples/robot/subsystems", target)

        self.branch_and_merge(
            lambda: self.put("bench/main_processor/configuration/side.toml",
                             "b = 2\n"),
            add_merge_symlink)
        merge = self.head()[:12]
        found = check_commissioning.check(self.base)
        self.assertEqual(found, [
            f"{merge} robot/subsystems: non-regular file mode 120000"], found)

        # A directory symlink under an exempt directory still passes.
        self.restart()
        exempt_link = os.path.join(self.repo, "examples/robot/subsystems_link")
        os.symlink("subsystems", exempt_link)
        self.commit("examples: symlink inside exempt dir")
        self.assertEqual(check_commissioning.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: in a criss-cross merge between --base and HEAD,
    # commits already reachable from --base are not re-checked, while new
    # commits on HEAD are still checked.
    def test_criss_cross_merge_skips_commits_already_in_base(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        aux = "bench/main_processor/configuration/subsystems/aux.toml"

        # Two branches A and B from base, each with an un-trailered CAN id
        # change (representing history already landed in --base).
        self.git("checkout", "-q", "-b", "branch_a", self.base)
        self.put(motor, MOTOR.replace("= 1", "= 2"))
        self.commit("a: change motor id")
        commit_a = self.head()

        self.git("checkout", "-q", "-b", "branch_b", self.base)
        self.put(aux, "[motors.aux]\ntype = \"TalonFX\"\ncan_id = 3\n")
        self.commit("b: add aux id")
        commit_b = self.head()

        # Criss-cross merges: base_tip merges B into A; head_branch merges A
        # into B. Both A and B are merge bases of base_tip and head_branch.
        self.git("checkout", "-q", "-b", "base_branch", commit_a)
        self.git("merge", "-q", "--no-ff", "-m", "merge b into a", commit_b)
        base_tip = self.head()

        self.git("checkout", "-q", "-b", "head_branch", commit_b)
        self.git("merge", "-q", "--no-ff", "-m", "merge a into b", commit_a)
        bases = self.git("merge-base", "--all", base_tip, "HEAD").splitlines()
        self.assertEqual(set(bases), {commit_a, commit_b})

        # Clean commit on head_branch: neither A nor B should be re-checked.
        self.put("README.md", "note\n")
        self.commit("docs: clean note")
        self.assertEqual(check_commissioning.check(base_tip), [])

        # A real CAN id change on head_branch after the criss-cross merge is
        # still caught (and only that commit).
        self.put(motor, MOTOR.replace("= 1", "= 9"))
        self.commit("bench: renumber after criss-cross")
        head_tip = self.head()[:12]
        found = check_commissioning.check(base_tip)
        self.assertEqual(len(found), 1, found)
        self.assertTrue(found[0].startswith(head_tip), found)
        self.assertIn("from 2 to 9", found[0])

    # REQ-DEV-33, RULES.md 4: non-UTF-8 bytes in a commit message must not
    # crash git() with UnicodeDecodeError.
    def test_non_utf8_commit_message_does_not_crash(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        self.put(motor, MOTOR.replace("= 1", "= 8"))
        self.git("add", "-A")
        tree = self.git("write-tree").strip()
        proc = subprocess.run(
            ["git", "commit-tree", tree, "-p", self.base],
            input=b"bench: non-utf8 \xff\xfe message\n",
            cwd=self.repo,
            env=ENV,
            capture_output=True,
            check=True,
        )
        oid = proc.stdout.decode("ascii").strip()
        self.git("reset", "--hard", "-q", oid)
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("from 1 to 8", found[0])

    def push(self, remote, rev, branch):
        """Leaves the remote-tracking `<remote>/<branch>` at rev, as a push
        of rev to `branch` of `remote` (added on first use) does; the
        checker reads only that ref, so no remote repository is made."""
        if remote not in self.git("remote").split():
            self.git("remote", "add", remote, os.path.join(scratch(), remote))
        self.git("update-ref", f"refs/remotes/{remote}/{branch}", rev)

    # REQ-DEV-33, RULES.md 4: --unpushed excuses only what an origin branch
    # holds. A commit only a peer's remote holds (one named like origin
    # included), or a local or peer upstream, has met no CI, so it is
    # judged: on a branch, detached, or brought in by a merge.
    def test_unpushed_judges_a_commit_only_a_peer_remote_holds(self):
        self.push("origin", self.base, "main")
        self.edit_configs("bench/main_processor/configuration")
        self.commit("bench: tidy the config")
        peer_only = self.head()
        for remote in ("mac", "origin2", "origin-peer"):
            self.push(remote, peer_only, "main")
        self.git("branch", "-q", "local", peer_only)
        for upstream in ("mac/main", "local"):
            self.git("branch", "-q", f"--set-upstream-to={upstream}")
            found = check_commissioning.check()
            self.assertEqual(len(found), 2, (upstream, found))
        self.git("checkout", "-q", "--detach")
        self.assertEqual(len(check_commissioning.check()), 2)

        self.git("checkout", "-q", "-b", "merging", self.base)
        self.put("README.md", "note\n")
        self.commit("docs: note")
        self.git("merge", "-q", "--no-ff", "-m", "merge the peer's", peer_only)
        found = check_commissioning.check()
        self.assertEqual([f[:12] for f in found], [peer_only[:12]] * 2, found)

        # Once a branch of origin holds it, origin's CI has it.
        self.push("origin", peer_only, "feature/tidy")
        self.assertEqual(check_commissioning.check(), [])

    # REQ-DEV-33, RULES.md 4: with no branch of a remote named origin,
    # nothing shows which commits are new, and --unpushed fails closed.
    def test_unpushed_without_an_origin_branch_fails_closed(self):
        def refused():
            with self.assertRaisesRegex(check_commissioning.CannotCheck,
                                        "no remote-tracking branch of origin"):
                check_commissioning.check()

        refused()
        self.push("mac", "HEAD", "main")
        refused()
        self.push("origin", "HEAD", "main")
        self.assertEqual(check_commissioning.check(), [])
        self.git("remote", "rename", "origin", "github")
        refused()
        self.git("remote", "add", "origin", "/nonexistent")
        refused()

    # REQ-DEV-33, RULES.md 4: `log.showSignature=true` on a signed commit must
    # not leak GPG verification output into the `Commissioned-By:` trailer read
    # and silently bypass commissioning enforcement.
    def test_signed_commit_under_log_show_signature_still_fails(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        self.put(motor, MOTOR.replace("= 1", "= 7"))
        self.git("add", "-A")
        tree = self.git("write-tree").strip()
        raw_commit = (
            f"tree {tree}\n"
            f"parent {self.base}\n"
            "author t <t@example.com> 1700000000 +0000\n"
            "committer t <t@example.com> 1700000000 +0000\n"
            "gpgsig -----BEGIN PGP SIGNATURE-----\n"
            " \n"
            " iQIzBAABCAAdFiEE000000000000000000000000000FAmAAAAAACgkQ\n"
            " -----END PGP SIGNATURE-----\n"
            "\n"
            "bench: signed edit without trailer\n"
        ).encode("utf-8")
        proc = subprocess.run(
            ["git", "hash-object", "-t", "commit", "-w", "--stdin"],
            input=raw_commit,
            cwd=self.repo,
            env=ENV,
            capture_output=True,
            check=True,
        )
        signed_oid = proc.stdout.decode("ascii").strip()
        self.git("reset", "--hard", "-q", signed_oid)

        fake_gpg = os.path.join(scratch(), "fake_gpg.sh")
        with open(fake_gpg, "w", encoding="utf-8") as f:
            f.write("#!/bin/sh\necho 'gpg: Good signature from \"Agent\"' >&2\nexit 0\n")
        os.chmod(fake_gpg, 0o755)
        self.git("config", "gpg.program", fake_gpg)
        self.git("config", "log.showSignature", "true")

        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("from 1 to 7", found[0])

    # REQ-DEV-33, RULES.md 4: a malformed --base (such as a trailing dot that
    # would synthesize `<rev>...HEAD` if concatenated with `..HEAD`, a range,
    # or an empty/flag-like rev) must exit 2 rather than passing silently.
    def test_malformed_base_revisions_fail_closed(self):
        base_branch = self.current_branch()
        self.git("checkout", "-q", "-b", "topic", self.base)
        self.put("README.md", "ahead of base\n")
        self.commit("docs: ahead of base")
        for bad_base in (
            f"{base_branch}.",
            f"{self.base}.",
            "HEAD~1.",
            f"{base_branch}..HEAD",
            f"{base_branch}...HEAD",
            "",
            "--all",
        ):
            with self.subTest(base=bad_base):
                with mock.patch("sys.stderr", new_callable=io.StringIO):
                    self.assertEqual(
                        check_commissioning.main([f"--base={bad_base}"]), 2)

    # REQ-DEV-33, RULES.md 4: `i18n.logOutputEncoding=UTF-16` must not re-encode
    # `git log`'s NUL-framed commit/trailer stream and break commissioning checks.
    def test_utf16_log_output_encoding_still_reports_findings(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        self.put(motor, MOTOR.replace("= 1", "= 8"))
        self.commit("bench: edit under utf16 logOutputEncoding")
        self.git("config", "i18n.logOutputEncoding", "UTF-16")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("from 1 to 8", found[0])

    # REQ-DEV-33, RULES.md 4: in a linked worktree (where `.git` is a gitfile),
    # a rule in the common git dir's `info/attributes` still fails closed.
    def test_linked_worktree_reads_common_info_attributes(self):
        wt = os.path.join(scratch(), "linked_wt")
        self.git("worktree", "add", "-q", "-b", "wt_branch", wt, self.base)
        self.assertTrue(os.path.isfile(os.path.join(wt, ".git")))
        info = os.path.join(self.repo, ".git", "info", "attributes")
        os.makedirs(os.path.dirname(info), exist_ok=True)
        with open(info, "w", encoding="utf-8") as f:
            f.write("*.toml -merge\n")
        prev = os.getcwd()
        os.chdir(wt)
        try:
            with mock.patch("sys.stderr", new_callable=io.StringIO) as err:
                self.assertEqual(
                    check_commissioning.main(["--base", self.base]), 2)
            self.assertIn("info/attributes sets attributes", err.getvalue())
        finally:
            os.chdir(prev)

    # REQ-DEV-33, RULES.md 4: local `trailer.*` git config (`trailer.<k>.key`,
    # `trailer.separators`) must not make non-trailer lines pass as
    # `Commissioned-By:`; a genuine `Commissioned-By: <name>` trailer in the
    # final trailer block still passes even with `trailer.*` configured.
    def test_trailer_git_config_overrides_do_not_bypass(self):
        motor = "bench/main_processor/configuration/subsystems/motor.toml"
        cases = (
            ("trailer.cb.key", "Commissioned-By", "bench: edit\n\ncb: A Person"),
            ("trailer.separators", ":#",
             "bench: edit\n\nCommissioned-By# A Person"),
            ("trailer.separators", "=",
             "bench: edit\n\nCommissioned-By=A Person"),
        )
        for key, value, message in cases:
            with self.subTest(config=f"{key}={value}"):
                self.restart()
                self.put(motor, MOTOR.replace("= 1", "= 7"))
                self.commit(message)
                self.git("config", key, value)
                found = check_commissioning.check(self.base)
                self.assertEqual(len(found), 1, found)
                self.assertIn("from 1 to 7", found[0])

        # Git notes carrying a trailer line do not exempt a commit either.
        self.restart()
        self.put(motor, MOTOR.replace("= 1", "= 7"))
        self.commit("bench: edit with note")
        self.git("notes", "add", "-m", "Commissioned-By: A Person", "HEAD")
        found = check_commissioning.check(self.base)
        self.assertEqual(len(found), 1, found)
        self.assertIn("from 1 to 7", found[0])

        # A real `Commissioned-By: <name>` trailer is still accepted even when
        # the developer has `trailer.*` configured locally.
        self.restart()
        self.git("config", "trailer.separators", "=")
        self.put(motor, MOTOR.replace("= 1", "= 7"))
        self.commit("bench: commission at the robot\n\nCommissioned-By: A Person")
        self.assertEqual(check_commissioning.check(self.base), [])


TELEOP = '[subsystem]\nname = "teleop"\nnode = "@talos//talOS/teleop:node"\n'
INTAKE = '[subsystem]\nname = "intake"\n' + MOTOR.replace("drive", "intake")
REPOSITORY_ROBOT = """\
[robot]
name = "my_robot"
commissioned = false

[[subsystems]]
name = "teleop"
path = "subsystems/teleop.toml"

[[subsystems]]
name = "intake"
path = "subsystems/intake.toml"
defaults = "fixtures/motor_defaults.toml"
"""
REPOSITORY_SIM = 'include = "robot.inc"\n\n[simulation]\nphysics = true\n'


class RobotRepositoryTest(ScratchRepository):
    """A robot repository made by `new_robot --standalone` runs this check
    as `bazel run @talos//tools:check_commissioning -- --base origin/main`
    (its prepush.sh): from Bazel's runfiles directory, on the repository
    `BUILD_WORKSPACE_DIRECTORY` names, whose configs lie at its root."""

    def populate(self):
        CheckCommissioningTest.populate(self)
        # The scratch repository becomes the robot's: its configs at the
        # root, robot_sim.toml including robot.toml through a file of
        # another name, and a defaults file under an exempt directory.
        self.git("rm", "-rq", ".")
        self.put("robot.toml", REPOSITORY_ROBOT)
        self.put("robot.inc", REPOSITORY_ROBOT)
        self.put("robot_sim.toml", REPOSITORY_SIM)
        self.put("subsystems/teleop.toml", TELEOP)
        self.put("subsystems/intake.toml", INTAKE)
        self.put("fixtures/motor_defaults.toml", "[motors.intake]\nbus = \"rio\"\n")
        self.put("README.md", "# my_robot\n")
        self.commit("my_robot: from new_robot --standalone",
                    "Commissioned-By: A Person")
        origin = scratch()
        self.git("init", "-q", "--bare", origin)
        self.git("remote", "add", "origin", origin)
        self.git("push", "-q", "origin", "HEAD:refs/heads/main")
        self.git("fetch", "-q", "origin")

    def restart(self):
        super().restart()
        # Bazel runs the tool in its runfiles directory, in no git work tree.
        os.chdir(scratch())

    def run_step(self):
        """(exit status, output) of the step a robot repository runs."""
        out = io.StringIO()
        with mock.patch.dict(os.environ,
                             {"BUILD_WORKSPACE_DIRECTORY": self.repo}), \
                mock.patch("sys.stdout", out), mock.patch("sys.stderr", out):
            status = check_commissioning.main(["--base", "origin/main"])
        return status, out.getvalue()

    # REQ-DEV-33, RULES.md 4: a robot repository's own configs are judged,
    # whatever the file, directory or spelling, and an unchanged one passes.
    def test_robot_repository_commits_are_judged_at_its_root(self):
        cases = (
            ("README.md", "# my_robot, at the robot\n", None),
            ("robot.toml",
             REPOSITORY_ROBOT.replace("commissioned = false",
                                      "commissioned=true"),
             "robot.toml: changes commissioned at robot.commissioned from "
             "false to true"),
            ("subsystems/intake.toml", INTAKE.replace("= 1", "= 7"),
             "subsystems/intake.toml: changes a CAN id: "
             "motors.intake.can_id from 1 to 7"),
            ("robot_sim.toml", REPOSITORY_SIM + "\n[robot]\ncommissioned = true\n",
             "robot_sim.toml: sets commissioned = true at robot.commissioned"),
            ("robot.inc",
             REPOSITORY_ROBOT.replace("commissioned = false",
                                      "commissioned = true"),
             "robot.inc: changes commissioned at robot.commissioned"),
            ("fixtures/motor_defaults.toml", "[motors.intake]\nbus = \"can1\"\n",
             "fixtures/motor_defaults.toml: changes a CAN bus: "
             "motors.intake.bus from \"rio\" to \"can1\""),
            ("practice/robot.toml", "[robot]\ncommissioned = true\n",
             "practice/robot.toml: sets commissioned = true"),
        )
        for path, text, finding in cases:
            with self.subTest(path=path):
                self.restart()
                self.put(path, text)
                self.commit("my_robot: edit")
                status, out = self.run_step()
                if finding is None:
                    self.assertEqual((status, out), (0, ""))
                else:
                    self.assertEqual(status, 1, out)
                    self.assertIn(finding, out)

        # A config moved to another directory leaves and arrives judged.
        self.restart()
        os.makedirs(os.path.join(self.repo, "main_processor"))
        self.git("mv", "subsystems/intake.toml",
                 "main_processor/intake.toml")
        self.commit("my_robot: move the intake")
        status, out = self.run_step()
        self.assertEqual(status, 1, out)
        self.assertIn("subsystems/intake.toml: removes a CAN id", out)
        self.assertIn("main_processor/intake.toml: sets a CAN id", out)

    # REQ-DEV-33, RULES.md 4: with no origin/main nothing shows which
    # commits are new, and the step fails closed.
    def test_robot_repository_without_origin_fails_closed(self):
        self.git("remote", "remove", "origin")
        status, out = self.run_step()
        self.assertEqual(status, 2, out)
        self.assertIn("origin/main", out)

    def run_pre_push(self, stdin_text, remote="origin"):
        """(exit status, output) of `check_commissioning --pre-push`."""
        out = io.StringIO()
        argv = ["--pre-push"]
        if remote is not None:
            argv.append(f"--remote={remote}")
        with mock.patch.dict(os.environ,
                             {"BUILD_WORKSPACE_DIRECTORY": self.repo}), \
                mock.patch("sys.stdin", io.StringIO(stdin_text)), \
                mock.patch("sys.stdout", out), mock.patch("sys.stderr", out):
            status = check_commissioning.main(argv)
        return status, out.getvalue()

    # REQ-DEV-33, RULES.md 4: --pre-push checks the refs git gives on stdin
    # rather than HEAD: a dirty non-HEAD branch, multi-ref push, lightweight
    # and annotated tags, force-push, and orphan branch are all caught; a
    # clean ref, deletion-only push, and already-up-to-date push pass; empty
    # stdin judges HEAD and malformed stdin fails closed.
    def test_pre_push_checks_pushed_refs_not_head(self):
        zero = "0" * 40
        main_oid = self.head()

        # Commit a commissioned change on branch `tune`, then check out clean
        # `main`: HEAD has nothing new, so --base origin/main would pass.
        self.git("checkout", "-q", "-b", "tune")
        self.put("robot.toml",
                 REPOSITORY_ROBOT.replace("commissioned = false",
                                          "commissioned = true"))
        self.commit("my_robot: enable commissioned on tune")
        tune_oid = self.head()
        self.git("tag", "-a", "v1", "-m", "release v1", tune_oid)
        ann_tag_oid = self.run_git("rev-parse", "refs/tags/v1").strip()
        self.git("tag", "v1-light", tune_oid)
        self.git("checkout", "-q", "main")
        self.put("README.md", "# my_robot clean\n")
        self.commit("docs: note on main")
        clean_main = self.head()

        # 1. Pushing dirty new branch `tune` while HEAD is on clean `main` fails.
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n")
        self.assertEqual(status, 1, out)
        self.assertIn("robot.toml: changes commissioned at robot.commissioned "
                      "from false to true", out)

        # 2. Pushing only clean `main` passes even while dirty `tune` exists
        # locally, and pushing both `main` and `tune` fails on `tune`.
        status, out = self.run_pre_push(
            f"refs/heads/main {clean_main} refs/heads/main {main_oid}\n")
        self.assertEqual((status, out), (0, ""))
        status, out = self.run_pre_push(
            f"refs/heads/main {clean_main} refs/heads/main {main_oid}\n"
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n")
        self.assertEqual(status, 1, out)
        self.assertIn(tune_oid[:12], out)

        # 3. Annotated and lightweight tags pointing to dirty `tune` fail, and
        # pushing both `tune` and `v1` reports the dirty commit once.
        for label, line in (
            ("annotated", f"refs/tags/v1 {ann_tag_oid} refs/tags/v1 {zero}\n"),
            ("lightweight",
             f"refs/tags/v1-light {tune_oid} refs/tags/v1-light {zero}\n"),
        ):
            with self.subTest(tag=label):
                status, out = self.run_pre_push(line)
                self.assertEqual(status, 1, out)
                self.assertIn("robot.toml: changes commissioned", out)
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n"
            f"refs/tags/v1 {ann_tag_oid} refs/tags/v1 {zero}\n")
        self.assertEqual(status, 1, out)
        self.assertEqual(out.count(tune_oid[:12]), 1, out)

        # 4. Updating an existing remote branch checks its new commits; an
        # unfetched remote OID falls back to remote main and still catches it.
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {main_oid}\n")
        self.assertEqual(status, 1, out)
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {'f' * 40}\n")
        self.assertEqual(status, 1, out)

        # 5. Deletion-only push passes even if HEAD were dirty; deletion plus
        # a dirty branch still fails on the dirty branch.
        self.git("checkout", "-q", "tune")
        status, out = self.run_pre_push(
            f"(delete) {zero} refs/heads/old {main_oid}\n")
        self.assertEqual((status, out), (0, ""))
        status, out = self.run_pre_push(
            f"(delete) {zero} refs/heads/old {main_oid}\n"
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n")
        self.assertEqual(status, 1, out)

        # 6. Empty stdin means git has no refs to push (e.g. "Everything
        # up-to-date"): exit 0 without judging HEAD, even while checked out on
        # dirty `tune`, whereas a blank line fails closed (exit 2).
        status, out = self.run_pre_push("")
        self.assertEqual((status, out), (0, ""))
        status, out = self.run_pre_push("\n")
        self.assertEqual(status, 2, out)
        # Local revision expressions with spaces still parse and get checked.
        self.git("checkout", "-q", "main")
        status, out = self.run_pre_push(
            f"HEAD^{{/a note}} {tune_oid} refs/heads/tune {zero}\n")
        self.assertEqual(status, 1, out)
        self.assertIn("robot.toml: changes commissioned", out)

        # 7. Pushing a new branch to a named remote other than `origin` uses
        # that remote's `main` (even when `origin` is absent), and URL pushes
        # fall back to `origin/main`.
        upstream = scratch()
        self.git("init", "-q", "--bare", upstream)
        self.git("remote", "add", "upstream", upstream)
        self.git("push", "-q", "upstream", f"{main_oid}:refs/heads/main")
        self.git("fetch", "-q", "upstream")
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n",
            remote=upstream)
        self.assertEqual(status, 1, out)

        # 8. Orphan branch (no merge base with remote main, naming the cause),
        # tag to a blob, malformed stdin, --remote without --pre-push, and
        # missing remote main all fail closed (exit 2).
        self.git("checkout", "-q", "--orphan", "orphan")
        self.put("robot.toml", "[robot]\ncommissioned = true\n")
        self.commit("orphan: commissioned")
        orphan_oid = self.head()
        self.git("checkout", "-q", "main")
        status, out = self.run_pre_push(
            f"refs/heads/orphan {orphan_oid} refs/heads/orphan {zero}\n")
        self.assertEqual(status, 2, out)
        self.assertIn("no common history", out)

        blob_oid = self.run_git("rev-parse", "HEAD:README.md").strip()
        self.git("tag", "-a", "blobtag", "-m", "blob", blob_oid)
        blob_tag_oid = self.run_git("rev-parse", "refs/tags/blobtag").strip()
        status, out = self.run_pre_push(
            f"refs/tags/blobtag {blob_tag_oid} refs/tags/blobtag {zero}\n")
        self.assertEqual(status, 2, out)

        status, out = self.run_pre_push("malformed\n")
        self.assertEqual(status, 2, out)

        with self.assertRaises(SystemExit) as bad_args:
            with mock.patch("sys.stderr", io.StringIO()):
                check_commissioning.main(["--base", "origin/main",
                                          "--remote=origin"])
        self.assertEqual(bad_args.exception.code, 2)

        # Removing `origin` still lets `upstream` resolve `upstream/main`.
        self.git("remote", "remove", "origin")
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n",
            remote="upstream")
        self.assertEqual(status, 1, out)
        # Removing `upstream` too leaves no remote main -> fail closed (exit 2)
        # for a real push, while empty stdin (nothing pushed) still exits 0.
        self.git("remote", "remove", "upstream")
        status, out = self.run_pre_push(
            f"refs/heads/tune {tune_oid} refs/heads/tune {zero}\n")
        self.assertEqual(status, 2, out)
        status, out = self.run_pre_push("")
        self.assertEqual((status, out), (0, ""))

    # REQ-DEV-33, RULES.md 4: --pre-push shares the batched log reader so a
    # pushed signed commit under log.showSignature=true or non-UTF-8
    # i18n.logOutputEncoding=UTF-16 still reports findings (exit 1).
    def test_pre_push_resists_show_signature_and_utf16_log_encoding(self):
        zero = "0" * 40
        main_oid = self.head()
        self.git("checkout", "-q", "-b", "signed_tune")
        self.put("robot.toml",
                 REPOSITORY_ROBOT.replace("commissioned = false",
                                          "commissioned = true"))
        self.git("add", "-A")
        tree = self.run_git("write-tree").strip()
        raw_commit = (
            f"tree {tree}\n"
            f"parent {main_oid}\n"
            "author t <t@example.com> 1700000000 +0000\n"
            "committer t <t@example.com> 1700000000 +0000\n"
            "gpgsig -----BEGIN PGP SIGNATURE-----\n"
            " \n"
            " iQIzBAABCAAdFiEE000000000000000000000000000FAmAAAAAACgkQ\n"
            " -----END PGP SIGNATURE-----\n"
            "\n"
            "my_robot: signed edit without trailer\n"
        ).encode("utf-8")
        proc = subprocess.run(
            ["git", "hash-object", "-t", "commit", "-w", "--stdin"],
            input=raw_commit, cwd=self.repo, env=ENV,
            capture_output=True, check=True)
        signed_oid = proc.stdout.decode("ascii").strip()
        self.git("reset", "--hard", "-q", signed_oid)
        self.git("checkout", "-q", "main")

        fake_gpg = os.path.join(scratch(), "fake_gpg_pre_push.sh")
        with open(fake_gpg, "w", encoding="utf-8") as f:
            f.write("#!/bin/sh\necho 'gpg: Good signature from \"Agent\"' >&2\nexit 0\n")
        os.chmod(fake_gpg, 0o755)
        self.git("config", "gpg.program", fake_gpg)
        self.git("config", "log.showSignature", "true")
        self.git("config", "i18n.logOutputEncoding", "UTF-16")

        status, out = self.run_pre_push(
            f"refs/heads/signed_tune {signed_oid} refs/heads/signed_tune {zero}\n")
        self.assertEqual(status, 1, out)
        self.assertIn("robot.toml: changes commissioned", out)


if __name__ == "__main__":
    unittest.main()
