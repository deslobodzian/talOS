"""Cohesive modules backing tools/check_commissioning.py (RULES.md 4, REQ-DEV-33).

Acyclic module hierarchy:
- `toml_guard.py`: path exemption policy, TOML guarded-key extraction and
  canonical 2-way/3-way merge diffing, pointer target extraction, and raw
  commit-message `Commissioned-By:` trailer validation (no git subprocesses).
- `git_stream.py`: pinned git command helpers, `BlobBatch`, NUL-framed
  `diff-tree`/`log`/`ls-tree` parsers, and `--pre-push` stdin/ref resolution.
- `reach.py`: tracked symlink and config pointer graph traversal (`Reach`).
- `evaluator.py`: TOML blob loading, commit/merge evaluation, and top-level
  `check` / `check_pre_push` entry points.
"""

from . import evaluator, git_stream, reach, toml_guard

__all__ = ["evaluator", "git_stream", "reach", "toml_guard"]
