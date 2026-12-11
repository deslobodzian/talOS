"""Unit tests for tools/check_commissioning.py on a scratch git repository.

Under RULES.md 4, an agent's commit that sets or changes `commissioned`,
changes a CAN id or bus (including via table header swaps, multiline/inline
tables, or unicode-escaped keys), re-points `include` or subsystem config
paths/defaults, or introduces unparseable TOML in a robot config fails; the
same change in an example no robot config points at, or by a person's commit
carrying `Commissioned-By: <name>`, passes.
"""

import contextlib
import functools
import io
import os
import re
import subprocess
import tempfile
import unittest
from unittest import mock

from tools import check_commissioning
from tools.commissioning import evaluator, git_stream, toml_guard
from tools.test_support import FakeBinDir, ScratchGitRepo, write_tree

BENCH_DIR = "bench/main_processor/configuration"
ROBOT_TOML = f"{BENCH_DIR}/robot.toml"
MOTOR_TOML = f"{BENCH_DIR}/subsystems/motor.toml"
EXTRA_TOML = f"{BENCH_DIR}/extra.toml"
MOTOR = '[motors.drive]\ntype = "TalonFX"\ncan_id = 1\n'
ROBOT = "[robot]\ncommissioned = false\n"
COMMISSIONED_TRUE = "[robot]\ncommissioned = true\n"
ZERO_OID = "0" * 40


def is_oid(arg):
    return re.fullmatch(r"[0-9a-f]{40}|[0-9a-f]{64}", arg) is not None


def is_pure_read(args):
    """Whether the arguments alone fix what this read of the checker's
    prints, in any repository and under any configuration."""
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
    """Cache `BlobBatch.read(oid)` by full object id across tests."""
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
    """Memoize pure git reads across tests so repeated identical reads skip
    spawning another git process."""
    answers = {}

    @functools.wraps(read)
    def wrapper(*args):
        if not is_pure_read(args):
            return read(*args)
        if args not in answers:
            answers[args] = read(*args)
        return answers[args]

    return wrapper


PURE_READS = {n: remembering(getattr(git_stream, n)) for n in ("git", "git_bytes")}
PURE_BLOB_READ = remembering_blob_read(git_stream.BlobBatch.read)


class ScratchRepository(unittest.TestCase):
    """Each test gets a copy of one scratch git repository built once in
    `setUpClass` via `ScratchGitRepo.copy()`, with pure checker reads cached."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls._fixture_repo = ScratchGitRepo()
        cls.addClassCleanup(cls._fixture_repo.close)
        cls._fixture_repo.git("config", "maintenance.auto", "false")
        cls._fixture_repo.git("config", "gc.auto", "0")
        fixture = cls.__new__(cls)
        fixture._scratch = cls._fixture_repo
        fixture.repo = str(cls._fixture_repo.path)
        fixture.tracked = None
        fixture._tmp_dirs = []
        fixture.populate()
        for td in fixture._tmp_dirs:
            cls.addClassCleanup(td.cleanup)
        cls.fixture_base = fixture.head()
        cls.fixture_files = fixture.files()

    def populate(self):
        raise NotImplementedError

    def make_tmpdir(self):
        td = tempfile.TemporaryDirectory(dir=os.environ.get("TEST_TMPDIR"))
        if hasattr(self, "_tmp_dirs"):
            self._tmp_dirs.append(td)
        else:
            self.addCleanup(td.cleanup)
        return td.name

    def setUp(self):
        for name, read in PURE_READS.items():
            patcher = mock.patch.object(git_stream, name, read)
            patcher.start()
            self.addCleanup(patcher.stop)
        blob_patcher = mock.patch.object(
            git_stream.BlobBatch, "read", PURE_BLOB_READ)
        blob_patcher.start()
        self.addCleanup(blob_patcher.stop)
        self.restart()

    def restart(self):
        """Starts over in a fresh copy of the class's repository at its base."""
        self._scratch = self._fixture_repo.copy()
        self.addCleanup(self._scratch.close)
        self.repo = str(self._scratch.path)
        self.base = self.fixture_base
        self.tracked = self.fixture_files
        cwd = os.getcwd()
        os.chdir(self.repo)
        self.addCleanup(os.chdir, cwd)

    def git(self, *args, check=True):
        self.tracked = None
        return self._scratch.git(*args, check=check)

    def run_git(self, *args, check=True):
        return self._scratch.git(*args, check=check)

    def head(self):
        """HEAD's commit, read from the ref file directly when loose."""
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
        write_tree(self.repo, {path: text})

    def symlink(self, rel_link, target):
        full = os.path.join(self.repo, rel_link)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        os.symlink(target, full)
        return full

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
        """Commits the whole work tree using `commit -a` when no untracked
        paths exist."""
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

    def commit_signed(self, parent_oid, message):
        """Commits the current work tree with a fake PGP signature block."""
        self.git("add", "-A")
        tree = self.run_git("write-tree").strip()
        raw_commit = (
            f"tree {tree}\n"
            f"parent {parent_oid}\n"
            "author t <t@example.com> 1700000000 +0000\n"
            "committer t <t@example.com> 1700000000 +0000\n"
            "gpgsig -----BEGIN PGP SIGNATURE-----\n"
            " \n"
            " iQIzBAABCAAdFiEE000000000000000000000000000FAmAAAAAACgkQ\n"
            " -----END PGP SIGNATURE-----\n"
            "\n"
            f"{message}\n"
        ).encode("utf-8")
        proc = subprocess.run(
            ["git", "hash-object", "-t", "commit", "-w", "--stdin"],
            input=raw_commit, cwd=self.repo, env=self._scratch.env,
            capture_output=True, check=True)
        oid = proc.stdout.decode("ascii").strip()
        self.git("reset", "--hard", "-q", oid)
        return oid

    def install_fake_gpg(self):
        fake = FakeBinDir()
        self.addCleanup(fake.close)
        gpg = fake.add(
            "fake_gpg.sh",
            'echo \'gpg: Good signature from "Agent"\' >&2\nexit 0\n',
        )
        self.git("config", "gpg.program", str(gpg))
        self.git("config", "log.showSignature", "true")

    def put_and_commit(self, path, text, message, *trailers):
        self.put(path, text)
        self.commit(message, *trailers)

    def add_bare_remote(self, name, ref="HEAD", branch="main"):
        remote = self.make_tmpdir()
        self.git("init", "-q", "--bare", remote)
        self.git("remote", "add", name, remote)
        self.git("push", "-q", name, f"{ref}:refs/heads/{branch}")
        self.git("fetch", "-q", name)
        return remote

    def assert_single_finding(self, expected, base=None):
        found = evaluator.check(self.base if base is None else base)
        self.assertEqual(len(found), 1, found)
        self.assertIn(expected, found[0])
        return found[0]


class CheckCommissioningTest(ScratchRepository):
    def populate(self):
        write_tree(self.repo, {
            f"{BENCH_DIR}/robot.toml": ROBOT,
            f"{BENCH_DIR}/subsystems/motor.toml": MOTOR,
            "examples/robot/robot.toml": ROBOT,
            "examples/robot/subsystems/motor.toml": MOTOR,
        })
        self.commit("base")

    def edit_configs(self, root):
        write_tree(self.repo, {
            f"{root}/robot.toml": COMMISSIONED_TRUE,
            f"{root}/subsystems/motor.toml": MOTOR.replace("= 1", "= 7"),
        })

    # REQ-DEV-33, RULES.md 4
    def test_robot_config_commissioning_or_can_id_change_fails(self):
        self.edit_configs(BENCH_DIR)
        self.commit("bench: tidy the config")
        found = evaluator.check(self.base)
        self.assertEqual(len(found), 2, found)
        text = "\n".join(found)
        self.assertIn(f"{ROBOT_TOML}: "
                      "changes commissioned at robot.commissioned from false "
                      "to true", text)
        self.assertIn("motor.toml: changes a CAN id: motors.drive.can_id "
                      "from 1 to 7", text)

        # Removing or flipping commissioned back to false also fails.
        self.restart()
        self.put_and_commit(ROBOT_TOML, "[robot]\n", "bench: remove commissioned")
        self.assert_single_finding(
            "removes commissioned = false at robot.commissioned")

    # REQ-DEV-33, RULES.md 4
    def test_trailer_covers_only_its_own_commit(self):
        self.edit_configs(BENCH_DIR)
        self.commit("bench: commission at the robot",
                    "Commissioned-By: A Person")
        self.assertEqual(evaluator.check(self.base), [])
        # A later commit without the trailer is still checked.
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 8"), "bench: renumber")
        self.assert_single_finding(
            "changes a CAN id: motors.drive.can_id from 7 to 8")

    # REQ-DEV-33, RULES.md 4: every spelling the TOML parser accepts is seen.
    def test_dotted_inline_quoted_and_commented_keys_fail(self):
        cases = (
            ("robot.commissioned = true", "sets commissioned = true"),
            ("commissioned=true", "sets commissioned = true"),
            ('"commissioned" = true  # at the robot',
             "sets commissioned = true"),
            ('drive = { type = "TalonFX", can_id = 3 }', "sets a CAN id"),
            ("'can_id' = 3", "sets a CAN id"),
            ("motors.drive.can_id=3 # moved", "sets a CAN id"),
            ('bus = "Shooter"', "sets a CAN bus"),
            ('bus="canivore"', "sets a CAN bus"),
            ('motors.drive.bus = "Shooter" # moved', "sets a CAN bus"),
            ('drive = { type = "TalonFX", bus = "Shooter" }',
             "sets a CAN bus"),
            ('"bus" = "Shooter"', "sets a CAN bus"),
            ("'bus' = \"Shooter\"", "sets a CAN bus"),
            ("[[motors]]\ncan_id = 3", "sets a CAN id: motors[0].can_id"),
        )
        for line, expected in cases:
            with self.subTest(line=line):
                self.restart()
                self.put_and_commit(EXTRA_TOML, f"{line}\n", "bench: respell")
                self.assertIn(expected, "\n".join(evaluator.check(self.base)))

    # REQ-DEV-33, RULES.md 4: moving a device to another CAN bus changes its
    # physical address without touching can_id, including adding/removing bus.
    def test_can_bus_add_change_remove_and_merge_fail(self):
        for label, content, expected in (
            ("add bus", MOTOR + 'bus = "Shooter"\n',
             'motor.toml: sets a CAN bus: motors.drive.bus = "Shooter"'),
            ("move bus", MOTOR + 'bus = "rio"\n',
             'motor.toml: changes a CAN bus: motors.drive.bus from "Shooter" to "rio"'),
            ("remove bus", MOTOR,
             'motor.toml: removes a CAN bus: motors.drive.bus = "rio"'),
        ):
            before = self.head()
            self.put_and_commit(MOTOR_TOML, content, f"bench: {label}")
            self.assert_single_finding(expected, before)

        before = self.head()
        self.branch_and_merge(
            lambda: self.put(f"{BENCH_DIR}/side.toml", "b = 2\n"),
            lambda: self.put(MOTOR_TOML, MOTOR + 'bus = "canivore"\n'))
        merge = self.head()[:12]
        self.assertEqual(evaluator.check(before), [
            f'{merge} {MOTOR_TOML}: sets a CAN bus: motors.drive.bus = "canivore"'])

    # REQ-DEV-33, RULES.md 4: TOML basic-string unicode escapes in double-quoted
    # keys decode before key matching, both when added and when removed.
    def test_unicode_escaped_quoted_keys_fail(self):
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
                self.put_and_commit(EXTRA_TOML, f"{line}\n", "bench: unicode escape key")
                self.assertIn(expected, "\n".join(evaluator.check(self.base)))

        for line, expected in (
            (r'"\u0063an_id" = 5', "removes a CAN id"),
            (r'"\u0062us" = "canivore"', "removes a CAN bus"),
        ):
            with self.subTest(remove=line):
                self.restart()
                self.put_and_commit(EXTRA_TOML, f"{line}\n", "bench: seed",
                                    "Commissioned-By: A Person")
                before = self.head()
                self.put_and_commit(EXTRA_TOML, "ok = 1\n", "bench: remove escaped key")
                self.assertIn(expected, "\n".join(evaluator.check(before)))

    # REQ-DEV-33, RULES.md 4: single-quoted literal keys do not process TOML
    # escapes and escaped backslashes stay literal (valid TOML, unrelated keys).
    def test_literal_single_quoted_escapes_pass(self):
        self.put(
            ROBOT_TOML,
            ROBOT
            + r"'\u0063an_id' = 5" + "\n"
            + r"'\u0062us' = 'canivore'" + "\n"
            + r"'\u0063ommissioned' = true" + "\n"
            + "[other]\n"
            + r'"\\u0063an_id" = 5' + "\n",
        )
        self.commit("bench: literal escapes")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: a comment, string value or unrelated key naming
    # a guarded word is not a guarded key.
    def test_comment_string_and_unrelated_keys_pass(self):
        self.put(ROBOT_TOML,
                 ROBOT + '# set commissioned = true or bus = "Shooter"\n'
                 'note = "can_id = 3, bus = Shooter"\n'
                 'can_bus = "rio"\n'
                 'bus_name = "Shooter"\n'
                 "can_bus_count = 2\n"
                 "[subsystems.bus]\n")
        self.commit("bench: comment and unrelated keys")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: the developer's git configuration changes nothing.
    def test_no_prefix_diff_config_still_fails(self):
        self.git("config", "diff.noprefix", "true")
        self.edit_configs(BENCH_DIR)
        self.commit("bench: tidy the config")
        self.assertEqual(len(evaluator.check(self.base)), 2)

    # REQ-DEV-33, RULES.md 4: git quotes a path with a non-ASCII byte and
    # tab-terminates one with a space; neither hides the config.
    def test_config_path_git_quotes_or_tab_terminates_fails(self):
        for root in ("bench/main_processor/configuración", "bench/robot two"):
            with self.subTest(root=root):
                self.put_and_commit(f"{root}/motor.toml", MOTOR, "bench: add")
                before = self.head()
                self.put_and_commit(f"{root}/motor.toml", MOTOR.replace("= 1", "= 7"), "bench: renumber")
                self.assert_single_finding(f" {root}/motor.toml: ", before)

    # REQ-DEV-33, RULES.md 4: a gitattributes `-diff` (binary) mark, which
    # the same commit can add, does not hide a changed line.
    def test_config_marked_binary_still_fails(self):
        self.put(".gitattributes", "*.toml -diff\n")
        self.edit_configs(BENCH_DIR)
        self.commit("bench: tidy the config")
        self.assertEqual(len(evaluator.check(self.base)), 2)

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
        self.put(f"{BENCH_DIR}/notes.toml", "a = 1\n")
        self.commit("bench: notes")
        self.git("merge", "-q", "--no-ff", "--no-commit", "side")
        if resolve:
            resolve()
        self.commit("merge side")
        return side

    # REQ-DEV-33, RULES.md 4: a CAN id written while resolving a merge, in
    # neither parent, is the merge's own change.
    def test_can_id_added_by_a_merge_resolution_fails(self):
        self.branch_and_merge(
            lambda: self.put(f"{BENCH_DIR}/side.toml", "b = 2\n"),
            lambda: self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 9")))
        merge = self.head()[:12]
        self.assertEqual(evaluator.check(self.base), [
            f"{merge} {MOTOR_TOML}: changes a CAN id: motors.drive.can_id from "
            "1 to 9"])

    # REQ-DEV-33, RULES.md 4: a clean merge repeats no finding; the merged
    # branch's own commit is what is checked.
    def test_clean_merge_reports_only_the_branch_commit(self):
        side = self.branch_and_merge(lambda: self.edit_configs(BENCH_DIR))
        found = evaluator.check(self.base)
        self.assertEqual(len(found), 2, found)
        for line in found:
            self.assertTrue(line.startswith(side[:12]), found)

    def merge_keeps_the_old_id(self, merge_main_into_branch):
        """A person renumbers a motor here (with the trailer) after branch
        `old` forked; a merge of the two keeps `old`'s copy of the file."""
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "old")
        self.put(f"{BENCH_DIR}/side.toml", "b = 2\n")
        self.commit("old: unrelated")
        self.git("checkout", "-q", here)
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 5"))
        self.commit("bench: renumber at the robot",
                    "Commissioned-By: A Person")
        person = self.head()
        if merge_main_into_branch:
            self.git("checkout", "-q", "old")
            self.git("merge", "-q", "--no-commit", here)
            self.git("checkout", "HEAD", "--", MOTOR_TOML)
        else:
            self.git("checkout", "-q", "-b", "feature")
            self.git("merge", "-q", "--no-ff", "--no-commit", "old")
            self.git("checkout", "old", "--", MOTOR_TOML)
        self.commit("merge")
        return person, self.head()[:12]

    # REQ-DEV-33, RULES.md 4: a merge that takes a branch's stale copy of a
    # config reverts a person's CAN id; the revert is the merge's change.
    def test_merge_reverting_a_commissioned_can_id_fails(self):
        for main_into_branch in (False, True):
            with self.subTest(merge_main_into_branch=main_into_branch):
                self.restart()
                person, merge = self.merge_keeps_the_old_id(main_into_branch)
                self.assertEqual(evaluator.check(person), [
                    f"{merge} {MOTOR_TOML}: changes a CAN id: motors.drive.can_id "
                    "from 5 to 1"])

    # REQ-DEV-33, RULES.md 4: a `-merge` attribute committed on the branch
    # (a .gitattributes, which nothing else checks) does not hide a reverted id.
    def test_merge_attribute_does_not_hide_a_reverted_can_id(self):
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "f")
        self.put(".gitattributes", "*.toml -merge\n")
        self.put(MOTOR_TOML, MOTOR.replace("TalonFX", "Kraken"))
        self.commit("f: attributes and a type")
        self.git("checkout", "-q", here)
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 5"))
        self.commit("bench: renumber at the robot",
                    "Commissioned-By: A Person")
        person = self.head()
        self.git("checkout", "-q", "f")
        # Conflicts: the file merges as binary.
        self.git("merge", "-q", "--no-commit", here, check=False)
        self.git("checkout", "--ours", "--", MOTOR_TOML)
        self.commit("merge")
        self.assertIn("changes a CAN id: motors.drive.can_id from 5 to 1",
                      "\n".join(evaluator.check(person)))

    # REQ-DEV-33, RULES.md 4: resolving a merge conflict where both parents
    # changed the same CAN id requires human commissioning sign-off.
    def test_merge_conflict_on_can_id_fails(self):
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "side")
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 6"), "side: renumber", "Commissioned-By: A Person")
        self.git("checkout", "-q", here)
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 5"), "main: renumber", "Commissioned-By: A Person")
        person = self.head()
        self.git("merge", "-q", "--no-commit", "side", check=False)
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 5"), "merge picking main")
        self.assert_single_finding("resolves a merge conflict on a CAN id", person)

    # REQ-DEV-33, RULES.md 4: .git/info/attributes applies whatever the
    # attribute source, so a rule there fails the check closed.
    def test_local_info_attributes_fail_closed(self):
        self.put(".git/info/attributes", "# a comment is fine\n*.toml -merge\n")
        with mock.patch("sys.stderr", new_callable=io.StringIO) as err:
            self.assertEqual(check_commissioning.main(["--base", self.base]), 2)
        self.assertIn("info/attributes sets attributes", err.getvalue())

    # REQ-DEV-33, RULES.md 4: a git without --attr-source fails closed.
    def test_merge_under_a_git_without_remerge_diff_fails_closed(self):
        self.branch_and_merge(
            lambda: self.put(f"{BENCH_DIR}/side.toml", "b = 2\n"))
        real = git_stream.git

        def old_git(*args):
            return ("git version 2.35.8\n" if args == ("version",)
                    else real(*args))

        with mock.patch.object(git_stream, "git", old_git), \
                mock.patch("sys.stderr", new_callable=io.StringIO) as err:
            self.assertEqual(check_commissioning.main(["--base", self.base]), 2)
        self.assertIn("needs git 2.40 or later", err.getvalue())

    # REQ-DEV-33, RULES.md 4: git cannot re-merge an octopus merge, so one
    # that changes a robot config is reported rather than skipped.
    def test_octopus_merge_changing_a_config_fails(self):
        here = self.current_branch()
        for name in ("a", "b"):
            self.git("checkout", "-q", "-b", name, here)
            self.put(f"{BENCH_DIR}/{name}.toml", "x = 1\n")
            self.commit(name)
        self.git("checkout", "-q", here)
        self.git("merge", "-q", "--no-ff", "--no-commit", "a", "b")
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 9"))
        self.commit("merge a and b")
        merge = self.head()[:12]
        found = evaluator.check(self.base)
        self.assertTrue(found, found)
        self.assertTrue(all(line.startswith(merge) for line in found), found)
        self.assertIn(MOTOR_TOML, "\n".join(found))

    def criss_cross(self, edit_a, edit_b):
        """Builds a two-merge-base criss-cross between `a` and `b`, applies
        edit_a/edit_b, merges `b` into `a`, and returns the merge's short id."""
        here = self.current_branch()
        firsts = {}
        for name in ("a", "b"):
            self.git("checkout", "-q", "-b", name, here)
            self.put(f"{BENCH_DIR}/{name}.toml", "x = 1\n")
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
        ed = lambda p, t, m, *tr: (lambda: self.put_and_commit(p, t, m, *tr))
        unrelated = lambda s: ed(f"{BENCH_DIR}/{s}2.toml", "y = 2\n", f"{s}: unrelated")

        cases = (
            ("first parent commissioned",
             ed(ROBOT_TOML, COMMISSIONED_TRUE, "a: commission", "Commissioned-By: A Person"),
             unrelated("b"),
             f"{ROBOT_TOML}: changes commissioned at robot.commissioned from false to true"),
            ("second parent can_id",
             unrelated("a"),
             ed(MOTOR_TOML, MOTOR.replace("= 1", "= 5"), "b: renumber", "Commissioned-By: A Person"),
             f"{MOTOR_TOML}: changes a CAN id: motors.drive.can_id from 1 to 5"),
            ("non-guarded edit",
             ed(MOTOR_TOML, MOTOR.replace("TalonFX", "Kraken"), "a: retype"),
             unrelated("b"), None),
        )
        for label, edit_a, edit_b, expected in cases:
            with self.subTest(case=label):
                self.restart()
                merge = self.criss_cross(edit_a, edit_b)
                want = [] if expected is None else [f"{merge} {expected}"]
                self.assertEqual(evaluator.check(self.base), want)

    # REQ-DEV-33, RULES.md 4: an unrelated-history merge (no merge base) is
    # compared with every parent, so the configs it brings in are its own.
    def test_unrelated_history_merge_bringing_in_a_config_fails(self):
        here = self.current_branch()

        def merge_orphan(files):
            self.git("checkout", "-q", "--orphan", "other")
            write_tree(self.repo, files)
            self.commit("other: root", "Commissioned-By: A Person")
            self.git("checkout", "-q", here)
            # An add/add conflict on motor.toml.
            self.git("merge", "-q", "--no-ff", "--no-commit",
                     "--allow-unrelated-histories", "other", check=False)
            self.git("checkout", "other", "--", ".")
            self.commit("merge other")
            return self.head()[:12]

        second = f"{BENCH_DIR}/second.toml"
        cases = (
            ({second: COMMISSIONED_TRUE},
             f"{second}: sets commissioned = true at robot.commissioned"),
            ({MOTOR_TOML: MOTOR.replace("= 1", "= 7")},
             f"{MOTOR_TOML}: changes a CAN id: motors.drive.can_id from 1 to 7"),
            ({f"{BENCH_DIR}/notes.toml": "x = 1\n"}, None),
        )
        for files, expected in cases:
            with self.subTest(files=list(files)):
                self.restart()
                merge = merge_orphan(files)
                want = [] if expected is None else [f"{merge} {expected}"]
                self.assertEqual(evaluator.check(self.base), want)

    # REQ-DEV-33, RULES.md 4: parents of a two-parent merge that changed a
    # CAN id to the same value did not change it differently, so the merge
    # adds nothing; each parent's own commit is what is checked.
    def test_merge_of_the_same_can_id_change_reports_only_the_parents(self):
        here = self.current_branch()
        self.git("checkout", "-q", "-b", "side")
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 5"), "side: renumber")
        side = self.head()[:12]
        self.git("checkout", "-q", here)
        self.put_and_commit(MOTOR_TOML, "# same id\n" + MOTOR.replace("= 1", "= 5"), "main: renumber")
        main = self.head()[:12]
        self.git("merge", "-q", "--no-ff", "-m", "merge side", "side")
        found = evaluator.check(self.base)
        self.assertEqual(sorted(line.split()[0] for line in found),
                         sorted([side, main]), found)

    # REQ-DEV-33, RULES.md 4: examples carry placeholder ids.
    def test_example_config_passes(self):
        self.edit_configs("examples/robot")
        self.commit("examples: renumber the placeholder")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: multiline strings inside inline tables cannot
    # hide bus or can_id additions or later edits.
    def test_multiline_string_in_inline_table_hiding_can_id_and_bus_fails(self):
        body = (
            "[subsystems.a.motors]\n"
            'lead = {type = """\n'
            'TalonFX""", bus = "Drive", can_id = 7}\n'
        )
        self.put_and_commit(MOTOR_TOML, body, "bench: add multiline inline table motor")
        text = "\n".join(evaluator.check(self.base))
        self.assertIn("subsystems.a.motors.lead.bus", text)
        self.assertIn("subsystems.a.motors.lead.can_id", text)

        # Once present, editing bus or can_id on line 2 must also fail.
        self.restart()
        self.put_and_commit(MOTOR_TOML, body, "bench: seed multiline inline table",
                            "Commissioned-By: A Person")
        before = self.head()
        self.put_and_commit(MOTOR_TOML, body.replace("can_id = 7", "can_id = 9"),
                            "bench: edit line 2 can_id")
        self.assertIn("subsystems.a.motors.lead.can_id",
                      "\n".join(evaluator.check(before)))

    # REQ-DEV-33, RULES.md 4: single-line triple-quoted strings inside inline
    # tables cannot hide bus or can_id keys.
    def test_single_line_triple_quoted_strings_in_inline_table_fail(self):
        for line in (
            'lead = {note=\'\'\'it\'s\'\'\', bus = "Drive", can_id = 7}',
            'lead = {note="""a"b""", bus = "Shooter", can_id = 8}',
        ):
            with self.subTest(line=line):
                self.restart()
                self.put(EXTRA_TOML, f"[motors]\n{line}\n")
                self.commit("bench: triple-quoted inline table")
                text = "\n".join(evaluator.check(self.base))
                self.assertIn("motors.lead.bus", text)
                self.assertIn("motors.lead.can_id", text)

    # REQ-DEV-33, RULES.md 4: changing include or subsystem config pointers
    # re-points device configs and must fail; unrelated [teleop.defaults] passes.
    def test_changing_include_or_subsystem_paths_fails(self):
        base_manifest = (
            'include = "base.toml"\n'
            + ROBOT
            + '\n[[subsystems]]\nname = "arm"\npath = "subsystems/arm.toml"\n'
            + 'defaults = "shared/arm_defaults.toml"\n'
            + '\n[[subsystems]]\nname = "wrist"\npath = "subsystems/wrist.toml"\n'
        )
        write_tree(self.repo, {
            ROBOT_TOML: base_manifest,
            MOTOR_TOML: '[subsystem]\nname = "motor"\ndefaults = "shared/d.toml"\n'
            + MOTOR,
        })
        self.commit("bench: seed manifest", "Commissioned-By: A Person")
        seeded = self.head()

        cases = (
            ("change include", ROBOT_TOML,
             base_manifest.replace('"base.toml"', '"other.toml"'), "include"),
            ("remove include", ROBOT_TOML,
             base_manifest.replace('include = "base.toml"\n', ""), "include"),
            ("change subsystem path", ROBOT_TOML,
             base_manifest.replace('"subsystems/arm.toml"',
                                   '"subsystems/arm_alt.toml"'),
             "subsystems[arm].path"),
            ("change subsystem defaults", ROBOT_TOML,
             base_manifest.replace('"shared/arm_defaults.toml"',
                                   '"shared/other.toml"'),
             "subsystems[arm].defaults"),
            ("swap subsystem names", ROBOT_TOML,
             base_manifest.replace('name = "arm"', 'name = "__tmp__"')
                          .replace('name = "wrist"', 'name = "arm"')
                          .replace('name = "__tmp__"', 'name = "wrist"'),
             "subsystems[arm].path"),
            ("change [subsystem] defaults", MOTOR_TOML,
             '[subsystem]\nname = "motor"\ndefaults = "shared/alt.toml"\n'
             + MOTOR, "subsystem.defaults"),
        )
        for label, target, content, expected in cases:
            with self.subTest(case=label):
                self.git("reset", "--hard", seeded)
                self.put_and_commit(target, content, f"bench: {label}")
                self.assertIn(expected, "\n".join(evaluator.check(seeded)))

        # Unrelated [teleop.defaults] table is not a config pointer.
        self.git("reset", "--hard", seeded)
        self.put_and_commit(
            f"{BENCH_DIR}/subsystems/teleop.toml",
            '[subsystem]\nname = "teleop"\n[teleop.defaults]\ndeadband = 0.05\n',
            "bench: add teleop defaults")
        self.assertEqual(evaluator.check(seeded), [])

    # REQ-DEV-33, RULES.md 4: once a person's commit points a config at a
    # file without the .toml suffix, editing a CAN id, `commissioned`, or
    # making it unparseable still fails.
    def test_pointed_at_file_of_any_extension_is_guarded(self):
        conf = f"{BENCH_DIR}/subsystems/motor.conf"
        inc = f"{BENCH_DIR}/base.inc"
        write_tree(self.repo, {
            ROBOT_TOML: 'include = "base.inc"\n\n[[subsystems]]\n'
            'name = "motor"\npath = "subsystems/motor.conf"\n',
            inc: ROBOT,
            conf: '[subsystem]\nname = "motor"\n' + MOTOR,
        })
        self.commit("bench: point at .conf and .inc files",
                    "Commissioned-By: A Person")
        seeded = self.head()

        cases = (
            ("a CAN id in a .conf subsystem file", conf,
             '[subsystem]\nname = "motor"\n' + MOTOR.replace("= 1", "= 4"),
             "motor.conf: changes a CAN id: motors.drive.can_id from 1 to 4"),
            ("commissioned in an included .inc", inc, COMMISSIONED_TRUE,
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
                self.assert_single_finding(expected, seeded)

    # REQ-DEV-33, RULES.md 4: a file under an exempt directory that a robot
    # config points at, directly, through another reached file or through a
    # symlink, is guarded; re-pointing a symlink on the way fails too.
    def test_exempt_file_a_robot_config_points_at_is_guarded(self):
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
                self.put(ROBOT_TOML, ROBOT + '\n[[subsystems]]\nname = "motor"\n'
                         f'path = "{up}{pointer}"\n')
                if files:
                    write_tree(self.repo, files)
                for link, target in links:
                    self.symlink(link, target)
                self.commit("bench: use the example motor",
                            "Commissioned-By: A Person")
                seeded = self.head()
                self.put_and_commit(motor, MOTOR.replace("= 1", "= 4"), "examples: renumber")
                self.assert_single_finding(
                    f"{motor}: changes a CAN id: motors.drive.can_id from 1 to 4", seeded)
                for link, _ in links:
                    self.git("reset", "-q", "--hard", seeded)
                    os.remove(os.path.join(self.repo, link))
                    self.symlink(link, "elsewhere")
                    self.commit("examples: re-point the link")
                    found = evaluator.check(seeded)
                    self.assertTrue(found)
                    for line in found:
                        self.assertIn(f"{link}: non-regular file mode 120000",
                                      line)

        # The pointer and the edit in one push, without a trailer: each fails.
        for together in (True, False):
            with self.subTest(pointer_with_the_edit=together):
                self.restart()
                self.put(ROBOT_TOML, ROBOT + '\n[[subsystems]]\nname = "motor"\n'
                         f'path = "{up}robot/subsystems/motor.toml"\n')
                if not together:
                    self.commit("bench: use the example motor")
                self.put(motor, MOTOR.replace("= 1", "= 4"))
                self.commit("examples: renumber")
                found = evaluator.check(self.base)
                self.assertEqual(len(found), 2, found)
                text = "\n".join(found)
                self.assertIn(f"{ROBOT_TOML}: sets a subsystem config pointer",
                              text)
                self.assertIn(f"{motor}: changes a CAN id", text)

    # REQ-DEV-33, RULES.md 4: a config the launcher opens through a symlink
    # is the file it leads to: editing that target still fails.
    def test_file_a_symlinked_config_leads_to_is_guarded(self):
        cases = (
            ("a robot.toml file symlink",
             ((f"{BENCH_DIR}/live.toml", "../../../secret/robot.real"),),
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
                    self.symlink(link, to)
                self.commit("bench: link the config", "Commissioned-By: A")
                seeded = self.head()
                self.put(target, text.replace("= false", "= true")
                         .replace("= 1", "= 4"))
                self.commit("bench: edit the linked config")
                self.assert_single_finding(f" {target}: changes", seeded)

    # REQ-DEV-33: a file no config points at is not a config, whatever it
    # says, so notes and scripts beside a config may mention CAN ids.
    def test_file_no_config_points_at_passes(self):
        write_tree(self.repo, {
            f"{BENCH_DIR}/NOTES.md": "Set can_id = 3 at the robot.\n",
            f"{BENCH_DIR}/spare.conf": "commissioned = true\ncan_id = 3\n",
        })
        self.commit("bench: notes")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: swapping two device table headers remaps physical
    # CAN ids/buses without touching any can_id or bus line.
    def test_swapping_device_table_headers_fails(self):
        def two_motors(first, second, id2, bus2):
            b2 = f'bus = "{bus2}"\n' if bus2 else ""
            return (
                f'[subsystems.a.motors.{first}]\ntype = "TalonFX"\n'
                'can_id = 1\nbus = "Drive"\n\n'
                f'[subsystems.a.motors.{second}]\ntype = "TalonFX"\n'
                f"can_id = {id2}\n{b2}"
            )

        cases = (
            ("different ids", 2, "Drive",
             ("subsystems.a.motors.lead.can_id from 1 to 2",
              "subsystems.a.motors.follower.can_id from 2 to 1")),
            ("explicit vs default bus", 1, None,
             ("removes a CAN bus: subsystems.a.motors.lead.bus",
              "sets a CAN bus: subsystems.a.motors.follower.bus")),
        )
        for label, id2, bus2, expected in cases:
            with self.subTest(case=label):
                self.restart()
                self.put_and_commit(MOTOR_TOML, two_motors("lead", "follower", id2, bus2),
                                    f"bench: seed {label}", "Commissioned-By: A Person")
                seeded = self.head()
                self.put_and_commit(MOTOR_TOML, two_motors("follower", "lead", id2, bus2),
                                    f"bench: swap {label}")
                text = "\n".join(evaluator.check(seeded))
                for needle in expected:
                    self.assertIn(needle, text)

    # REQ-DEV-33, RULES.md 4: unparseable TOML, invalid UTF-8, or a symlink in
    # a robot config fails closed naming the file.
    def test_invalid_toml_and_symlink_fail_closed(self):
        for label, raw in (
            ("unclosed header", b"[motors.drive\ncan_id = 1\n"),
            ("invalid escape", b'"\\uD800" = 1\n'),
            ("unknown escape", b'"\\q" = 1\n'),
            ("invalid utf-8", b"\xff\xfe[robot]\n"),
        ):
            with self.subTest(case=label):
                self.restart()
                with open(os.path.join(self.repo, ROBOT_TOML), "wb") as f:
                    f.write(raw)
                self.commit(f"bench: broken {label}")
                found = evaluator.check(self.base)
                self.assertTrue(found, label)
                self.assertIn(ROBOT_TOML, found[0])
                self.assertIn("invalid TOML", found[0])

        # Symlinked .toml fails closed (could point to an exempt directory).
        self.restart()
        self.symlink(f"{BENCH_DIR}/link.toml",
                     "../../../examples/robot/robot.toml")
        self.commit("bench: symlink config")
        self.assert_single_finding("non-regular file mode 120000")

        # Invalid TOML under an exempt directory still passes.
        self.restart()
        self.put("examples/robot/robot.toml", "[broken\n")
        self.commit("examples: broken")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: uppercase/mixed-case .toml extensions are checked,
    # while EXEMPT_DIRECTORIES stay exact-case so exemptions are not widened.
    def test_case_insensitive_toml_extensions_fail(self):
        for rel in (
            f"{BENCH_DIR}/EXTRA.TOML",
            f"{BENCH_DIR}/Motor.Toml",
            "TESTS/robot/Config.TOML",
            "FIXTURES/robot/Config.TOML",
        ):
            with self.subTest(path=rel):
                self.restart()
                self.put_and_commit(rel, COMMISSIONED_TRUE, f"bench: add {rel}")
                self.assert_single_finding(f" {rel}: sets commissioned = true")

        # Verify uppercase EXAMPLES/ is not exempted.
        self.restart()
        self.git("rm", "-rq", "examples")
        self.commit("remove lowercase examples fixture")
        no_examples_base = self.head()
        upper_ex = "EXAMPLES/robot/extra.toml"
        self.put_and_commit(upper_ex, COMMISSIONED_TRUE, f"bench: add {upper_ex}")
        self.assert_single_finding(f" {upper_ex}: sets commissioned = true", no_examples_base)

        # Editing a CAN id in a mixed-case .Toml file fails too.
        self.restart()
        mixed = f"{BENCH_DIR}/subsystems/Drive.Toml"
        self.put_and_commit(mixed, MOTOR, "bench: seed mixed-case config",
                            "Commissioned-By: A Person")
        seeded = self.head()
        self.put_and_commit(mixed, MOTOR.replace("= 1", "= 9"), "bench: edit mixed-case can_id")
        self.assert_single_finding(
            f" {mixed}: changes a CAN id: motors.drive.can_id from 1 to 9", seeded)

        # Exact-case exempt directory with uppercase .TOML still passes.
        self.restart()
        self.put_and_commit("examples/robot/EXTRA.TOML", COMMISSIONED_TRUE, "examples: uppercase config")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: any non-exempt symlink (including a directory
    # symlink with no .toml suffix) fails closed; exempt symlinks pass.
    def test_non_exempt_directory_symlink_fails_closed(self):
        link_rel = "robot/subsystems"
        self.symlink(link_rel, "../examples/robot/subsystems")
        self.commit("robot: symlink subsystems directory")
        self.assert_single_finding(f" {link_rel}: non-regular file mode 120000")

        # Replacing a non-exempt symlink with a regular non-TOML file fails
        # closed on the parent symlink without parsing the regular file as TOML.
        self.restart()
        link_full = self.symlink(link_rel, "../examples/robot/subsystems")
        self.commit("robot: seed symlink", "Commissioned-By: A Person")
        seeded = self.head()
        os.unlink(link_full)
        self.put(link_rel, "not valid toml = = =\n")
        self.commit("robot: replace symlink with regular file")
        self.assert_single_finding(
            f" {link_rel}: non-regular file mode 120000 (parent)", seeded)

        # Introducing a non-exempt directory symlink in a merge fails closed.
        self.restart()
        self.branch_and_merge(
            lambda: self.put(f"{BENCH_DIR}/side.toml", "b = 2\n"),
            lambda: self.symlink(link_rel, "../examples/robot/subsystems"))
        merge = self.head()[:12]
        self.assertEqual(evaluator.check(self.base), [
            f"{merge} {link_rel}: non-regular file mode 120000"])

        # A directory symlink under an exempt directory still passes.
        self.restart()
        self.symlink("examples/robot/subsystems_link", "subsystems")
        self.commit("examples: symlink inside exempt dir")
        self.assertEqual(evaluator.check(self.base), [])

    # REQ-DEV-33, RULES.md 4: in a criss-cross merge between --base and HEAD,
    # commits already reachable from --base are not re-checked, while new
    # commits on HEAD are still checked.
    def test_criss_cross_merge_skips_commits_already_in_base(self):
        aux = f"{BENCH_DIR}/subsystems/aux.toml"
        self.git("checkout", "-q", "-b", "branch_a", self.base)
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 2"))
        self.commit("a: change motor id")
        commit_a = self.head()

        self.git("checkout", "-q", "-b", "branch_b", self.base)
        self.put(aux, '[motors.aux]\ntype = "TalonFX"\ncan_id = 3\n')
        self.commit("b: add aux id")
        commit_b = self.head()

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
        self.assertEqual(evaluator.check(base_tip), [])

        # A real CAN id change on head_branch after the criss-cross merge is
        # still caught (and only that commit).
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 9"))
        self.commit("bench: renumber after criss-cross")
        head_tip = self.head()[:12]
        finding = self.assert_single_finding("from 2 to 9", base_tip)
        self.assertTrue(finding.startswith(head_tip), finding)

    # REQ-DEV-33, RULES.md 4: non-UTF-8 bytes in a commit message must not
    # crash git() with UnicodeDecodeError.
    def test_non_utf8_commit_message_does_not_crash(self):
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 8"))
        self.git("add", "-A")
        tree = self.git("write-tree").strip()
        proc = subprocess.run(
            ["git", "commit-tree", tree, "-p", self.base],
            input=b"bench: non-utf8 \xff\xfe message\n",
            cwd=self.repo, env=self._scratch.env,
            capture_output=True, check=True)
        self.git("reset", "--hard", "-q", proc.stdout.decode("ascii").strip())
        self.assert_single_finding("from 1 to 8")

    def push(self, remote, rev, branch):
        """Leaves the remote-tracking `<remote>/<branch>` at rev."""
        if remote not in self.git("remote").split():
            self.git("remote", "add", remote,
                     os.path.join(self.make_tmpdir(), remote))
        self.git("update-ref", f"refs/remotes/{remote}/{branch}", rev)

    # REQ-DEV-33, RULES.md 4: --unpushed excuses only what an origin branch
    # holds. A commit only a peer's remote holds, or a local/peer upstream,
    # is judged: on a branch, detached, or brought in by a merge.
    def test_unpushed_judges_a_commit_only_a_peer_remote_holds(self):
        self.push("origin", self.base, "main")
        self.edit_configs(BENCH_DIR)
        self.commit("bench: tidy the config")
        peer_only = self.head()
        for remote in ("mac", "origin2", "origin-peer"):
            self.push(remote, peer_only, "main")
        self.git("branch", "-q", "local", peer_only)
        for upstream in ("mac/main", "local"):
            self.git("branch", "-q", f"--set-upstream-to={upstream}")
            found = evaluator.check()
            self.assertEqual(len(found), 2, (upstream, found))
        self.git("checkout", "-q", "--detach")
        self.assertEqual(len(evaluator.check()), 2)

        self.git("checkout", "-q", "-b", "merging", self.base)
        self.put("README.md", "note\n")
        self.commit("docs: note")
        self.git("merge", "-q", "--no-ff", "-m", "merge the peer's", peer_only)
        found = evaluator.check()
        self.assertEqual([f[:12] for f in found], [peer_only[:12]] * 2, found)

        # Once a branch of origin holds it, origin's CI has it.
        self.push("origin", peer_only, "feature/tidy")
        self.assertEqual(evaluator.check(), [])

    # REQ-DEV-33, RULES.md 4: with no branch of a remote named origin,
    # nothing shows which commits are new, and --unpushed fails closed.
    def test_unpushed_without_an_origin_branch_fails_closed(self):
        def refused():
            with self.assertRaisesRegex(toml_guard.CannotCheck,
                                        "no remote-tracking branch of origin"):
                evaluator.check()

        refused()
        self.push("mac", "HEAD", "main")
        refused()
        self.push("origin", "HEAD", "main")
        self.assertEqual(evaluator.check(), [])
        self.git("remote", "rename", "origin", "github")
        refused()
        self.git("remote", "add", "origin", "/nonexistent")
        refused()

    # REQ-DEV-33, RULES.md 4: `log.showSignature=true` on a signed commit must
    # not leak GPG verification output into the `Commissioned-By:` trailer read.
    def test_signed_commit_under_log_show_signature_still_fails(self):
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 7"))
        self.commit_signed(self.base, "bench: signed edit without trailer")
        self.install_fake_gpg()
        self.assert_single_finding("from 1 to 7")

    # REQ-DEV-33, RULES.md 4: a malformed --base must exit 2 rather than
    # passing silently.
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
        self.put(MOTOR_TOML, MOTOR.replace("= 1", "= 8"))
        self.commit("bench: edit under utf16 logOutputEncoding")
        self.git("config", "i18n.logOutputEncoding", "UTF-16")
        self.assert_single_finding("from 1 to 8")

    # REQ-DEV-33, RULES.md 4: in a linked worktree (where `.git` is a gitfile),
    # a rule in the common git dir's `info/attributes` still fails closed.
    def test_linked_worktree_reads_common_info_attributes(self):
        wt = os.path.join(self.make_tmpdir(), "linked_wt")
        self.git("worktree", "add", "-q", "-b", "wt_branch", wt, self.base)
        self.assertTrue(os.path.isfile(os.path.join(wt, ".git")))
        self.put(".git/info/attributes", "*.toml -merge\n")
        prev = os.getcwd()
        os.chdir(wt)
        try:
            with mock.patch("sys.stderr", new_callable=io.StringIO) as err:
                self.assertEqual(
                    check_commissioning.main(["--base", self.base]), 2)
            self.assertIn("info/attributes sets attributes", err.getvalue())
        finally:
            os.chdir(prev)

    # REQ-DEV-33, RULES.md 4: local `trailer.*` git config and git notes must
    # not bypass `Commissioned-By:`; a genuine trailer still passes.
    def test_trailer_git_config_overrides_do_not_bypass(self):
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
                self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 7"), message)
                self.git("config", key, value)
                self.assert_single_finding("from 1 to 7")

        # Git notes carrying a trailer line do not exempt a commit either.
        self.restart()
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 7"), "bench: edit with note")
        self.git("notes", "add", "-m", "Commissioned-By: A Person", "HEAD")
        self.assert_single_finding("from 1 to 7")

        # A real `Commissioned-By: <name>` trailer is still accepted even when
        # the developer has `trailer.*` configured locally.
        self.restart()
        self.git("config", "trailer.separators", "=")
        self.put_and_commit(MOTOR_TOML, MOTOR.replace("= 1", "= 7"),
                            "bench: commission at the robot\n\nCommissioned-By: A Person")
        self.assertEqual(evaluator.check(self.base), [])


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
    (its prepush.sh), on `BUILD_WORKSPACE_DIRECTORY`."""

    def populate(self):
        CheckCommissioningTest.populate(self)
        self.git("rm", "-rq", ".")
        write_tree(self.repo, {
            "robot.toml": REPOSITORY_ROBOT,
            "robot.inc": REPOSITORY_ROBOT,
            "robot_sim.toml": REPOSITORY_SIM,
            "subsystems/teleop.toml": TELEOP,
            "subsystems/intake.toml": INTAKE,
            "fixtures/motor_defaults.toml": '[motors.intake]\nbus = "rio"\n',
            "README.md": "# my_robot\n",
        })
        self.commit("my_robot: from new_robot --standalone",
                    "Commissioned-By: A Person")
        self.add_bare_remote("origin")

    def restart(self):
        super().restart()
        # Bazel runs the tool in its runfiles directory, in no git work tree.
        os.chdir(self.make_tmpdir())

    def run_cli_main(self, argv, stdin_text=None):
        out = io.StringIO()
        with contextlib.ExitStack() as stack:
            stack.enter_context(mock.patch.dict(
                os.environ, {"BUILD_WORKSPACE_DIRECTORY": self.repo}))
            stack.enter_context(mock.patch("sys.stdout", out))
            stack.enter_context(mock.patch("sys.stderr", out))
            if stdin_text is not None:
                stack.enter_context(mock.patch("sys.stdin", io.StringIO(stdin_text)))
            status = check_commissioning.main(argv)
        return status, out.getvalue()

    def run_step(self):
        return self.run_cli_main(["--base", "origin/main"])

    def run_pre_push(self, stdin_text, remote="origin"):
        argv = ["--pre-push"]
        if remote is not None:
            argv.append(f"--remote={remote}")
        return self.run_cli_main(argv, stdin_text=stdin_text)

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
            ("robot_sim.toml", REPOSITORY_SIM + f"\n{COMMISSIONED_TRUE}",
             "robot_sim.toml: sets commissioned = true at robot.commissioned"),
            ("robot.inc",
             REPOSITORY_ROBOT.replace("commissioned = false",
                                      "commissioned = true"),
             "robot.inc: changes commissioned at robot.commissioned"),
            ("fixtures/motor_defaults.toml", '[motors.intake]\nbus = "can1"\n',
             'fixtures/motor_defaults.toml: changes a CAN bus: '
             'motors.intake.bus from "rio" to "can1"'),
            ("practice/robot.toml", COMMISSIONED_TRUE,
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
        self.git("mv", "subsystems/intake.toml", "main_processor/intake.toml")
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

    # REQ-DEV-33, RULES.md 4: --pre-push checks the refs git gives on stdin
    # rather than HEAD: dirty non-HEAD branch, multi-ref push, lightweight and
    # annotated tags, force-push, and orphan branch are caught; clean ref,
    # deletion-only, and empty stdin pass; malformed stdin fails closed.
    def test_pre_push_checks_pushed_refs_not_head(self):
        main_oid = self.head()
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

        tune_new = f"refs/heads/tune {tune_oid} refs/heads/tune {ZERO_OID}\n"
        main_upd = f"refs/heads/main {clean_main} refs/heads/main {main_oid}\n"
        del_line = f"(delete) {ZERO_OID} refs/heads/old {main_oid}\n"

        # 1-4. Dirty branch, clean branch, multi-ref, tags, update/unfetched OID.
        for label, stdin_text, want_rc, needle in (
            ("dirty new branch", tune_new, 1,
             "robot.toml: changes commissioned at robot.commissioned from false to true"),
            ("clean main only", main_upd, 0, None),
            ("main + dirty tune", main_upd + tune_new, 1, tune_oid[:12]),
            ("annotated tag", f"refs/tags/v1 {ann_tag_oid} refs/tags/v1 {ZERO_OID}\n",
             1, "robot.toml: changes commissioned"),
            ("lightweight tag", f"refs/tags/v1-light {tune_oid} refs/tags/v1-light {ZERO_OID}\n",
             1, "robot.toml: changes commissioned"),
            ("update existing remote",
             f"refs/heads/tune {tune_oid} refs/heads/tune {main_oid}\n", 1, None),
            ("unfetched remote OID",
             f"refs/heads/tune {tune_oid} refs/heads/tune {'f' * 40}\n", 1, None),
            ("local rev with spaces",
             f"HEAD^{{/a note}} {tune_oid} refs/heads/tune {ZERO_OID}\n",
             1, "robot.toml: changes commissioned"),
        ):
            with self.subTest(case=label):
                status, out = self.run_pre_push(stdin_text)
                if want_rc == 0:
                    self.assertEqual((status, out), (0, ""))
                else:
                    self.assertEqual(status, want_rc, out)
                    if needle:
                        self.assertIn(needle, out)

        # Pushing both `tune` and annotated tag `v1` reports the dirty commit once.
        status, out = self.run_pre_push(
            tune_new + f"refs/tags/v1 {ann_tag_oid} refs/tags/v1 {ZERO_OID}\n")
        self.assertEqual(status, 1, out)
        self.assertEqual(out.count(tune_oid[:12]), 1, out)

        # 5-6. Deletion-only and empty stdin pass even on dirty HEAD; deletion +
        # dirty fails; blank line fails closed.
        self.git("checkout", "-q", "tune")
        self.assertEqual(self.run_pre_push(del_line), (0, ""))
        self.assertEqual(self.run_pre_push(del_line + tune_new)[0], 1)
        self.assertEqual(self.run_pre_push(""), (0, ""))
        self.assertEqual(self.run_pre_push("\n")[0], 2)
        self.git("checkout", "-q", "main")

        # 7. Pushing to a named remote other than `origin` and URL pushes.
        upstream = self.add_bare_remote("upstream", ref=main_oid)
        self.assertEqual(self.run_pre_push(tune_new, remote=upstream)[0], 1)

        # 8. Orphan branch, blob tag, malformed stdin, bad CLI args, missing remote.
        self.git("checkout", "-q", "--orphan", "orphan")
        self.put("robot.toml", COMMISSIONED_TRUE)
        self.commit("orphan: commissioned")
        orphan_oid = self.head()
        self.git("checkout", "-q", "main")
        status, out = self.run_pre_push(
            f"refs/heads/orphan {orphan_oid} refs/heads/orphan {ZERO_OID}\n")
        self.assertEqual(status, 2, out)
        self.assertIn("no common history", out)

        blob_oid = self.run_git("rev-parse", "HEAD:README.md").strip()
        self.git("tag", "-a", "blobtag", "-m", "blob", blob_oid)
        blob_tag_oid = self.run_git("rev-parse", "refs/tags/blobtag").strip()
        self.assertEqual(
            self.run_pre_push(
                f"refs/tags/blobtag {blob_tag_oid} refs/tags/blobtag {ZERO_OID}\n")[0],
            2)
        self.assertEqual(self.run_pre_push("malformed\n")[0], 2)

        with self.assertRaises(SystemExit) as bad_args:
            with mock.patch("sys.stderr", io.StringIO()):
                check_commissioning.main(["--base", "origin/main",
                                          "--remote=origin"])
        self.assertEqual(bad_args.exception.code, 2)

        # Removing `origin` still lets `upstream` resolve `upstream/main`.
        self.git("remote", "remove", "origin")
        self.assertEqual(self.run_pre_push(tune_new, remote="upstream")[0], 1)
        # Removing `upstream` too leaves no remote main -> fail closed (exit 2)
        # for a real push, while empty stdin (nothing pushed) still exits 0.
        self.git("remote", "remove", "upstream")
        self.assertEqual(self.run_pre_push(tune_new)[0], 2)
        self.assertEqual(self.run_pre_push(""), (0, ""))

    # REQ-DEV-33, RULES.md 4: --pre-push shares the batched log reader so a
    # pushed signed commit under log.showSignature=true or non-UTF-8
    # i18n.logOutputEncoding=UTF-16 still reports findings (exit 1).
    def test_pre_push_resists_show_signature_and_utf16_log_encoding(self):
        main_oid = self.head()
        self.git("checkout", "-q", "-b", "signed_tune")
        self.put("robot.toml",
                 REPOSITORY_ROBOT.replace("commissioned = false",
                                          "commissioned = true"))
        signed_oid = self.commit_signed(
            main_oid, "my_robot: signed edit without trailer")
        self.git("checkout", "-q", "main")
        self.install_fake_gpg()
        self.git("config", "i18n.logOutputEncoding", "UTF-16")
        status, out = self.run_pre_push(
            f"refs/heads/signed_tune {signed_oid} refs/heads/signed_tune {ZERO_OID}\n")
        self.assertEqual(status, 1, out)
        self.assertIn("robot.toml: changes commissioned", out)


if __name__ == "__main__":
    unittest.main()
