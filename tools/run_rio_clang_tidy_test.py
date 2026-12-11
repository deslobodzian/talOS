"""Tests for tools/run_rio_clang_tidy.py."""

import json
import pathlib
import stat
import tempfile
import unittest

from tools import run_rio_clang_tidy as rio_tidy


def _write_fake_tidy(directory, body):
    path = directory / 'fake-clang-tidy'
    path.write_text('#!/bin/sh\n' + body, encoding='utf-8')
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return str(path)


class SanitizeArgumentsTest(unittest.TestCase):
    def test_strips_nostdinc_and_host_gcc_isystems_across_arch_and_ubuntu(self):
        raw = [
            '/usr/bin/g++', '-std=c++20', '-nostdinc', '-nostdinc++',
            '-I', '/repo/controller_processor/rio/src/main/include',
            '-I', '/repo/talOS',
            '-isystem', '/home/user/.gradle/caches/wpilib/include',
            '-isystem', '/usr/include/c++/13',
            '-isystem', '/usr/include/x86_64-linux-gnu/c++/13',
            '-isystem', '/usr/include/c++/16',
            '-isystem', '/usr/include/x86_64-linux-gnu',
            '-isystem', '/usr/lib/gcc/x86_64-linux-gnu/13/include',
            '-isystem', '/usr/lib/gcc/x86_64-linux-gnu/13/include-fixed',
            '-isystem', '/usr/lib/gcc/x86_64-pc-linux-gnu/16/include',
            '-isystem', '/usr/include',
            '-isystem/usr/local/include',
            '-isystem/usr/include/x86_64-linux-gnu/c++/14',
            '-isystem/home/user/.gradle/caches/phoenix/include',
            'Robot.cpp',
        ]
        self.assertEqual(
            rio_tidy.sanitize_arguments(raw, gcc_install_dir='/opt/gcc14'),
            [
                '/usr/bin/g++', '-std=c++20',
                '-I', '/repo/controller_processor/rio/src/main/include',
                '-I', '/repo/talOS',
                '-isystem', '/home/user/.gradle/caches/wpilib/include',
                '-isystem/home/user/.gradle/caches/phoenix/include',
                'Robot.cpp', '--gcc-install-dir=/opt/gcc14',
            ],
        )

    def test_sanitize_database_converts_command_and_resolves_symlinks(self):
        with tempfile.TemporaryDirectory() as tmp:
            real_dir = pathlib.Path(tmp) / 'real'
            real_dir.mkdir()
            src = real_dir / 'Robot.cpp'
            src.write_text('int main() { return 0; }\n', encoding='utf-8')
            link_dir = pathlib.Path(tmp) / 'link'
            link_dir.symlink_to(real_dir)
            cleaned = rio_tidy.sanitize_database([{
                'directory': str(link_dir),
                'file': 'Robot.cpp',
                'command': '/usr/bin/g++ -nostdinc -isystem /usr/include -I /repo/talOS Robot.cpp',
            }])
            self.assertEqual(len(cleaned), 1)
            self.assertNotIn('command', cleaned[0])
            self.assertEqual(cleaned[0]['file'], str(src.resolve()))
            self.assertEqual(
                cleaned[0]['arguments'],
                ['/usr/bin/g++', '-I', '/repo/talOS', 'Robot.cpp'],
            )


class MainFailClosedAndObserveTest(unittest.TestCase):
    def _make_fixture(self, tmp_path, sources=('A.cpp', 'B.cpp'), db_sources=None):
        src_dir = tmp_path / 'src'
        src_dir.mkdir()
        for rel in sources:
            path = src_dir / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('int x = 0;\n', encoding='utf-8')
        db = tmp_path / 'compile_commands.json'
        db.write_text(json.dumps([
            {
                'directory': str(tmp_path),
                'file': str(src_dir / rel),
                'arguments': ['/usr/bin/g++', '-nostdinc', '-isystem', '/usr/include', str(src_dir / rel)],
            }
            for rel in (sources if db_sources is None else db_sources)
        ]), encoding='utf-8')
        return src_dir, db

    def _run(self, db, src_dirs, tidy_bin, *extra):
        argv = ['--db', str(db), '--tidy-bin', tidy_bin]
        for d in (src_dirs if isinstance(src_dirs, (list, tuple)) else (src_dirs,)):
            argv.extend(['--src-dir', str(d)])
        return rio_tidy.main(argv + list(extra))

    def _run_main_and_test_dirs(self, base_dir, prod_rel, test_rel):
        main_dir = base_dir / prod_rel.parent
        test_dir = base_dir / test_rel.parent
        main_dir.mkdir(parents=True)
        test_dir.mkdir(parents=True)
        prod_src, test_src = base_dir / prod_rel, base_dir / test_rel
        prod_src.write_text('int a = 0;\n', encoding='utf-8')
        test_src.write_text('int b = 0;\n', encoding='utf-8')
        db = base_dir / 'compile_commands.json'
        db.write_text(json.dumps([
            {'directory': str(base_dir), 'file': str(s), 'arguments': ['/usr/bin/g++', str(s)]}
            for s in (prod_src, test_src)
        ]), encoding='utf-8')
        log_path = base_dir / 'calls.txt'
        fake = _write_fake_tidy(base_dir, f'printf "%s\\n" "$*" >> "{log_path}"\nexit 0\n')
        rc = self._run(db, (main_dir, test_dir), fake, '--jobs', '1')
        return rc, log_path.read_text(encoding='utf-8').splitlines()

    def test_missing_database_fails_closed_even_under_observe(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = pathlib.Path(tmp)
            src_dir = tmp_path / 'src'
            src_dir.mkdir()
            (src_dir / 'A.cpp').write_text('', encoding='utf-8')
            fake = _write_fake_tidy(tmp_path, 'exit 0\n')
            self.assertEqual(self._run(tmp_path / 'missing.json', src_dir, fake, '--observe'), 2)

    def test_nested_source_missing_from_db_fails_closed_even_under_observe(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = pathlib.Path(tmp)
            src_dir, db = self._make_fixture(
                tmp_path, sources=('A.cpp', 'sub/Nested.cpp'), db_sources=('A.cpp',),
            )
            fake = _write_fake_tidy(tmp_path, 'exit 0\n')
            self.assertEqual(self._run(db, src_dir, fake, '--observe'), 2)

    def test_findings_fail_strict_and_pass_observe(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = pathlib.Path(tmp)
            src_dir, db = self._make_fixture(tmp_path, sources=('A.cpp',))
            fake = _write_fake_tidy(
                tmp_path, 'echo "A.cpp:1:1: error: sample [bugprone-empty-catch]"\nexit 1\n',
            )
            self.assertEqual(self._run(db, src_dir, fake), 1)
            self.assertEqual(self._run(db, src_dir, fake, '--observe'), 0)

    def test_tool_and_parse_errors_fail_closed_even_under_observe(self):
        cases = {
            'compiler_error': (
                'echo "xmmintrin.h:54:1: error: bad [clang-diagnostic-error]"\n'
                'echo "Found compiler error(s)."\nexit 1\n'
            ),
            'yaml_config_error': 'echo "Error parsing .clang-tidy: YAML:1:1: error"\nexit 1\n',
            'exit_code_2': 'echo "A.cpp:1:1: error: sample [bugprone-empty-catch]"\nexit 2\n',
            'empty_crash_output': 'exit 1\n',
            'signal_kill': 'kill -9 $$\n',
            'fatal_error_with_lint_warning': (
                'echo "A.cpp:1:1: warning: sample [bugprone-empty-catch]"\n'
                'echo "A.cpp:2:10: fatal error: too many errors emitted"\nexit 1\n'
            ),
            'driver_error_with_lint_warning': (
                'echo "error: invalid value in -std=c++99"\n'
                'echo "A.cpp:1:1: warning: sample [bugprone-empty-catch]"\nexit 1\n'
            ),
        }
        for label, body in cases.items():
            with self.subTest(label=label), tempfile.TemporaryDirectory() as tmp:
                tmp_path = pathlib.Path(tmp)
                src_dir, db = self._make_fixture(tmp_path, sources=('A.cpp',))
                fake = _write_fake_tidy(tmp_path, body)
                self.assertEqual(self._run(db, src_dir, fake, '--observe'), 2)

    def test_clean_run_passes_header_filter_and_sanitized_db(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = pathlib.Path(tmp)
            src_dir, db = self._make_fixture(tmp_path, sources=('A.cpp', 'sub/Nested.cpp'))
            seen_db, seen_argv = tmp_path / 'seen.json', tmp_path / 'argv.txt'
            fake = _write_fake_tidy(
                tmp_path,
                f'printf "%s\\n" "$@" >> "{seen_argv}"\n'
                f'cp "$2/compile_commands.json" "{seen_db}"\nexit 0\n',
            )
            self.assertEqual(self._run(db, src_dir, fake), 0)
            sanitized = json.loads(seen_db.read_text(encoding='utf-8'))
            self.assertNotIn('-nostdinc', sanitized[0]['arguments'])
            self.assertNotIn('/usr/include', sanitized[0]['arguments'])
            argv_text = seen_argv.read_text(encoding='utf-8')
            self.assertIn(f'--header-filter={rio_tidy.DEFAULT_HEADER_FILTER}', argv_text)
            self.assertIn('Nested.cpp', argv_text)

    def test_exit_zero_tool_errors_and_warnings_are_not_ignored(self):
        for label, body, strict_rc, obs_rc in (
            ('yaml_error_exit_0', 'echo "Error parsing .clang-tidy: YAML:1:1: error: bad"\nexit 0\n', 2, 2),
            ('driver_error_exit_0', 'echo "error: invalid value in -std=c++99"\nexit 0\n', 2, 2),
            ('yaml_error_plus_warning_exit_0',
             'echo "Error parsing .clang-tidy: YAML:1:1: error: bad"\n'
             'echo "A.cpp:1:1: warning: empty catch [bugprone-empty-catch]"\nexit 0\n', 2, 2),
            ('warning_exit_0',
             'echo "A.cpp:1:1: warning: empty catch [bugprone-empty-catch]"\nexit 0\n', 1, 0),
            ('suppressed_warnings_exit_0',
             'echo "12 warnings generated."\n'
             'echo "Suppressed 12 warnings (12 in non-user code)."\nexit 0\n', 0, 0),
        ):
            with self.subTest(label=label), tempfile.TemporaryDirectory() as tmp:
                tmp_path = pathlib.Path(tmp)
                src_dir, db = self._make_fixture(tmp_path, sources=('A.cpp',))
                fake = _write_fake_tidy(tmp_path, body)
                self.assertEqual(self._run(db, src_dir, fake), strict_rc)
                self.assertEqual(self._run(db, src_dir, fake, '--observe'), obs_rc)

    def test_defaults_cover_main_and_test_dirs_and_apply_test_checks_only_to_tests(self):
        self.assertEqual(
            rio_tidy.DEFAULT_SRC_DIRS,
            (
                pathlib.Path('controller_processor/rio/src/main/cpp'),
                pathlib.Path('controller_processor/rio/src/test/cpp'),
            ),
        )
        with tempfile.TemporaryDirectory() as tmp:
            rc, calls = self._run_main_and_test_dirs(
                pathlib.Path(tmp),
                pathlib.Path('src/main/cpp/Robot.cpp'),
                pathlib.Path('src/test/cpp/Robot_test.cpp'),
            )
            self.assertEqual(rc, 0)
            self.assertEqual(len(calls), 2, calls)
            self.assertNotIn('--checks=', next(c for c in calls if 'Robot.cpp' in c))
            self.assertIn(f'--checks={rio_tidy.TEST_CHECKS}', next(c for c in calls if 'Robot_test.cpp' in c))

    def test_is_test_source_ignores_ancestor_test_directories(self):
        prod_abs = pathlib.Path('/tmp/test/repo/controller_processor/rio/src/main/cpp/Foo.cpp')
        test_helper_abs = pathlib.Path('/tmp/test/repo/controller_processor/rio/src/test/cpp/Helper.cpp')
        self.assertFalse(rio_tidy.is_test_source(prod_abs))
        self.assertFalse(rio_tidy.is_test_source(prod_abs, root=pathlib.Path('/tmp/test/repo')))
        self.assertTrue(rio_tidy.is_test_source(test_helper_abs, root=pathlib.Path('/tmp/test/repo')))
        self.assertFalse(rio_tidy.is_test_source(pathlib.Path('controller_processor/rio/src/main/cpp/Foo.cpp')))
        self.assertTrue(rio_tidy.is_test_source(pathlib.Path('controller_processor/rio/src/test/cpp/Helper.cpp')))

        with tempfile.TemporaryDirectory() as tmp:
            rc, calls = self._run_main_and_test_dirs(
                pathlib.Path(tmp) / 'test' / 'repo',
                pathlib.Path('controller_processor/rio/src/main/cpp/Robot.cpp'),
                pathlib.Path('controller_processor/rio/src/test/cpp/Helper.cpp'),
            )
            self.assertEqual(rc, 0)
            self.assertNotIn('--checks=', next(c for c in calls if 'Robot.cpp' in c))
            self.assertIn(f'--checks={rio_tidy.TEST_CHECKS}', next(c for c in calls if 'Helper.cpp' in c))

    def test_missing_or_empty_src_dir_fails_closed_even_under_observe(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = pathlib.Path(tmp)
            src_dir, db = self._make_fixture(tmp_path, sources=('A.cpp',))
            empty_dir = tmp_path / 'empty'
            empty_dir.mkdir()
            fake = _write_fake_tidy(tmp_path, 'exit 0\n')
            for bad_dir in (tmp_path / 'nonexistent', empty_dir):
                with self.subTest(bad_dir=bad_dir.name):
                    self.assertEqual(self._run(db, (src_dir, bad_dir), fake, '--observe'), 2)


if __name__ == '__main__':
    unittest.main()
