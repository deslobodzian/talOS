"""Operator controls map and collision detector (`robot controls`).

Discovers `robot.toml` (via `--config`, `deploy.toml`, or workspace lookup),
loads referenced `subsystems/*.toml` files (including `include` and `defaults`),
extracts controls across `driver`, `autonomous`, and every subsystem's
`[[teleop.bindings]]`, resolves symbolic Xbox button/axis names and POV angles,
prints a grouped table by joystick port, and exits 1 on any collision.

Strictly Python 3.9+ stdlib syntax (with a deterministic TOML fallback when
`tomllib` is unavailable on Python 3.9/3.10).
"""

import argparse
import ast
from dataclasses import dataclass
import math
import os
import posixpath
import re
import sys
from typing import Any, Dict, List, Optional, Set, Tuple

try:
    import tomllib  # type: ignore[import-not-found]
except ImportError:  # Python 3.9 / 3.10
    tomllib = None  # type: ignore[assignment]

from . import config

MIN_JOYSTICK_PORT = 0
MAX_JOYSTICK_PORT = 5
MIN_BUTTON_ID = 1
MAX_BUTTON_ID = 32
MIN_AXIS_ID = 0
MAX_AXIS_ID = 11
MIN_POV_INDEX = 0
MAX_POV_INDEX = 3
POV_STEP_DEG = 45
FULL_CIRCLE_DEG = 360
POV_DIRECTION_COUNT = 8
MAX_INCLUDE_DEPTH = 32

DEFAULT_AUTO_SELECTION_PORT = 0
DEFAULT_AUTO_SELECTION_POV_INDEX = 0
DEFAULT_AUTO_NEXT_DIR_INDEX = 2
DEFAULT_AUTO_PREVIOUS_DIR_INDEX = 6

# WPILib XboxController 1-based button IDs (1..10) & 0-based axis IDs (0..5),
# matching talOS/configuration/xbox_symbols.h.
XBOX_BUTTON_NAMES: Dict[int, str] = {
    1: "A", 2: "B", 3: "X", 4: "Y",
    5: "LEFT_BUMPER", 6: "RIGHT_BUMPER",
    7: "BACK", 8: "START",
    9: "LEFT_STICK", 10: "RIGHT_STICK",
}
XBOX_BUTTON_NAME_TO_ID: Dict[str, int] = {
    **{name: idx for idx, name in XBOX_BUTTON_NAMES.items()},
    "LB": 5, "RB": 6, "LS": 9, "RS": 10,
}
XBOX_AXIS_NAMES: Dict[int, str] = {
    0: "LEFT_X", 1: "LEFT_Y", 2: "LEFT_TRIGGER",
    3: "RIGHT_TRIGGER", 4: "RIGHT_X", 5: "RIGHT_Y",
}
XBOX_AXIS_NAME_TO_ID: Dict[str, int] = {
    **{name: idx for idx, name in XBOX_AXIS_NAMES.items()},
    "LX": 0, "LY": 1, "LT": 2, "RT": 3, "RX": 4, "RY": 5,
}
POV_COMPASS_LABELS: Dict[int, str] = {
    0: "N", 45: "NE", 90: "E", 135: "SE",
    180: "S", 225: "SW", 270: "W", 315: "NW",
}

DRIVER_CONTROL_KEYS: Tuple[str, ...] = (
    "forward_axis_index", "strafe_axis_index", "turn_axis_index",
    "rezero_button_id", "slow_mode_button_id", "robot_relative_button_id",
)
AUTO_SELECTION_KEYS: Tuple[str, ...] = (
    "selection_port", "selection_port_index", "selection_pov_index",
    "selection_next_direction_index", "selection_next_deg",
    "selection_previous_direction_index", "selection_previous_deg",
)
AUTO_DISCOVERY_SKIP_DIRS = frozenset({
    "controller_processor", "docs", "examples", "frc",
    "studio", "talOS", "talos", "third_party", "tools",
})


@dataclass(frozen=True)
class ControlEntry:
    """One resolved operator control binding."""

    kind: str  # "axis", "button", or "pov"
    port: int
    subsystem: str
    action: str
    button_id: Optional[int] = None
    modifier_button_id: Optional[int] = None
    axis_id: Optional[int] = None
    threshold: Optional[float] = None
    pov_index: Optional[int] = None
    pov_deg: Optional[int] = None
    radio_group: Optional[str] = None


@dataclass(frozen=True)
class Collision:
    """Two or more bindings sharing the same operator input."""

    kind: str  # "button" or "pov"
    port: int
    label: str
    entries: Tuple[ControlEntry, ...]


# --- Minimal Python 3.9 TOML parser (fallback when tomllib is absent) --------

_BARE_KEY_RE = re.compile(r"[A-Za-z0-9_-]+")
_INT_RE = re.compile(r"^[+-]?(?:0x[0-9A-Fa-f_]+|0o[0-7_]+|0b[01_]+|[0-9][0-9_]*)$")
_FLOAT_RE = re.compile(
    r"^[+-]?(?:(?:[0-9][0-9_]*\.[0-9][0-9_]*(?:[eE][+-]?[0-9][0-9_]*)?)"
    r"|(?:[0-9][0-9_]*[eE][+-]?[0-9][0-9_]*)|inf|nan)$"
)
_ESCAPES: Dict[str, str] = {
    "b": "\b", "t": "\t", "n": "\n", "f": "\f", "r": "\r", '"': '"', "\\": "\\",
}


class _TomlParser:
    """Recursive-descent TOML parser covering all talOS config constructs."""

    def __init__(self, text: str, source: str = "<toml>") -> None:
        self.text = text.replace("\r\n", "\n")
        self.source = source
        self.pos = 0
        self.length = len(self.text)

    def _error(self, msg: str) -> ValueError:
        lineno = self.text.count("\n", 0, self.pos) + 1
        return ValueError(f"{self.source}:{lineno}: {msg}")

    def _peek(self) -> str:
        return self.text[self.pos] if self.pos < self.length else ""

    def _skip_ws(self, newlines: bool = False, comments: bool = False) -> None:
        while self.pos < self.length:
            ch = self.text[self.pos]
            if ch in (" ", "\t") or (newlines and ch == "\n"):
                self.pos += 1
            elif comments and ch == "#":
                while self.pos < self.length and self.text[self.pos] != "\n":
                    self.pos += 1
            else:
                break

    def _parse_basic_string(self, multiline: bool) -> str:
        self.pos += 3 if multiline else 1
        if multiline and self._peek() == "\n":
            self.pos += 1
        out: List[str] = []
        while self.pos < self.length:
            if multiline and self.text.startswith('"""', self.pos):
                self.pos += 3
                while self._peek() == '"':
                    out.append('"')
                    self.pos += 1
                return "".join(out)
            ch = self.text[self.pos]
            if not multiline and ch == '"':
                self.pos += 1
                return "".join(out)
            if not multiline and ch == "\n":
                raise self._error("unterminated basic string")
            if ch == "\\":
                self.pos += 1
                esc = self._peek()
                if multiline and esc in (" ", "\t", "\n"):
                    while self.pos < self.length and self.text[self.pos] in (" ", "\t", "\n"):
                        self.pos += 1
                    continue
                if esc in _ESCAPES:
                    out.append(_ESCAPES[esc])
                    self.pos += 1
                elif esc in ("u", "U"):
                    width = 4 if esc == "u" else 8
                    self.pos += 1
                    hex_digits = self.text[self.pos:self.pos + width]
                    if len(hex_digits) != width:
                        raise self._error("truncated unicode escape")
                    out.append(chr(int(hex_digits, 16)))
                    self.pos += width
                else:
                    raise self._error(f"invalid escape \\{esc}")
            else:
                out.append(ch)
                self.pos += 1
        raise self._error("unterminated basic string")

    def _parse_literal_string(self, multiline: bool) -> str:
        delim = "'''" if multiline else "'"
        self.pos += len(delim)
        if multiline and self._peek() == "\n":
            self.pos += 1
        end = self.text.find(delim, self.pos)
        if end < 0:
            raise self._error("unterminated literal string")
        raw = self.text[self.pos:end]
        if not multiline and "\n" in raw:
            raise self._error("newline inside single-line literal string")
        self.pos = end + len(delim)
        return raw

    def _parse_dotted_key(self) -> List[str]:
        parts: List[str] = []
        while True:
            self._skip_ws()
            ch = self._peek()
            if ch == '"':
                parts.append(self._parse_basic_string(False))
            elif ch == "'":
                parts.append(self._parse_literal_string(False))
            else:
                m = _BARE_KEY_RE.match(self.text, self.pos)
                if not m:
                    raise self._error(f"expected key near {self.text[self.pos:self.pos + 16]!r}")
                self.pos = m.end()
                parts.append(m.group(0))
            self._skip_ws()
            if self._peek() != ".":
                return parts
            self.pos += 1

    def _parse_value(self) -> Any:
        self._skip_ws()
        if self.text.startswith('"""', self.pos):
            return self._parse_basic_string(True)
        if self.text.startswith("'''", self.pos):
            return self._parse_literal_string(True)
        ch = self._peek()
        if ch == '"':
            return self._parse_basic_string(False)
        if ch == "'":
            return self._parse_literal_string(False)
        if ch == "[":
            return self._parse_array()
        if ch == "{":
            return self._parse_inline_table()
        start = self.pos
        while self.pos < self.length and self.text[self.pos] not in " \t\n#,]}":
            self.pos += 1
        token = self.text[start:self.pos]
        if not token:
            raise self._error("expected value")
        if token in ("true", "false"):
            return token == "true"
        if _INT_RE.match(token):
            return int(token.replace("_", ""), 0)
        if _FLOAT_RE.match(token):
            return float(token.replace("_", ""))
        if re.match(r"^\d{4}-\d{2}-\d{2}", token):
            return token
        raise self._error(f"unsupported TOML value {token!r}")

    def _parse_array(self) -> List[Any]:
        self.pos += 1
        items: List[Any] = []
        while True:
            self._skip_ws(newlines=True, comments=True)
            if self._peek() == "]":
                self.pos += 1
                return items
            items.append(self._parse_value())
            self._skip_ws(newlines=True, comments=True)
            ch = self._peek()
            if ch == ",":
                self.pos += 1
            elif ch == "]":
                self.pos += 1
                return items
            else:
                raise self._error(f"expected ',' or ']' in array, got {ch!r}")

    def _parse_inline_table(self) -> Dict[str, Any]:
        self.pos += 1
        tbl: Dict[str, Any] = {}
        self._skip_ws()
        if self._peek() == "}":
            self.pos += 1
            return tbl
        while True:
            keys = self._parse_dotted_key()
            self._skip_ws()
            if self._peek() != "=":
                raise self._error("expected '=' in inline table")
            self.pos += 1
            _assign_nested(tbl, keys, self._parse_value(), self._error)
            self._skip_ws()
            ch = self._peek()
            if ch == ",":
                self.pos += 1
                self._skip_ws()
                if self._peek() == "}":
                    self.pos += 1
                    return tbl
            elif ch == "}":
                self.pos += 1
                return tbl
            else:
                raise self._error(f"expected ',' or '}}' in inline table, got {ch!r}")

    def parse(self) -> Dict[str, Any]:
        root: Dict[str, Any] = {}
        current = root
        while self.pos < self.length:
            self._skip_ws(newlines=True, comments=True)
            if self.pos >= self.length:
                break
            if self.text.startswith("[[", self.pos):
                self.pos += 2
                keys = self._parse_dotted_key()
                self._skip_ws()
                if not self.text.startswith("]]", self.pos):
                    raise self._error("expected ']]' closing array-of-tables header")
                self.pos += 2
                current = _ensure_table(root, keys, self._error, is_array=True)
            elif self._peek() == "[":
                self.pos += 1
                keys = self._parse_dotted_key()
                self._skip_ws()
                if self._peek() != "]":
                    raise self._error("expected ']' closing table header")
                self.pos += 1
                current = _ensure_table(root, keys, self._error, is_array=False)
            else:
                keys = self._parse_dotted_key()
                self._skip_ws()
                if self._peek() != "=":
                    raise self._error("expected '=' after key")
                self.pos += 1
                _assign_nested(current, keys, self._parse_value(), self._error)
            self._skip_ws(newlines=False, comments=True)
            if self.pos < self.length:
                if self.text[self.pos] != "\n":
                    raise self._error(f"unexpected trailing token {self.text[self.pos:self.pos + 16]!r}")
                self.pos += 1
        return root


def _assign_nested(target: Dict[str, Any], keys: List[str], val: Any, err_fn: Any) -> None:
    cur = target
    for part in keys[:-1]:
        nxt = cur.setdefault(part, {})
        if not isinstance(nxt, dict):
            raise err_fn(f"key {part!r} is not a table")
        cur = nxt
    if keys[-1] in cur:
        raise err_fn(f"duplicate key {keys[-1]!r}")
    cur[keys[-1]] = val


def _ensure_table(root: Dict[str, Any], keys: List[str], err_fn: Any, *, is_array: bool) -> Dict[str, Any]:
    cur: Any = root
    walk = keys[:-1] if is_array else keys
    for part in walk:
        nxt = cur.get(part)
        if nxt is None:
            nxt = {}
            cur[part] = nxt
            cur = nxt
        elif isinstance(nxt, dict):
            cur = nxt
        elif isinstance(nxt, list) and nxt and isinstance(nxt[-1], dict):
            cur = nxt[-1]
        else:
            raise err_fn(f"table path {'.'.join(keys)!r} conflicts at {part!r}")
    if not is_array:
        return cur
    arr = cur.setdefault(keys[-1], [])
    if not isinstance(arr, list):
        raise err_fn(f"[[{'.'.join(keys)}]]: {keys[-1]!r} is not an array")
    entry: Dict[str, Any] = {}
    arr.append(entry)
    return entry


def _parse_toml_fallback(text: str, source: str = "<toml>") -> Dict[str, Any]:
    return _TomlParser(text, source=source).parse()


def parse_toml(text: str, source: str = "<toml>") -> Dict[str, Any]:
    """Parse TOML via stdlib `tomllib` (3.11+) or the Python 3.9 fallback."""
    if tomllib is not None:
        try:
            return tomllib.loads(text)
        except Exception as exc:
            raise ValueError(f"{source}: invalid TOML: {exc}") from exc
    return _parse_toml_fallback(text, source=source)


# --- Config discovery & subsystem resolution ---------------------------------

def _bundle_config_from_build(repo_dir: str, bundle_target: str) -> Optional[str]:
    if not bundle_target.startswith("//"):
        return None
    pkg, _, tgt = bundle_target[2:].partition(":")
    tgt = tgt or posixpath.basename(pkg)
    pkg_dir = os.path.join(repo_dir, *pkg.split("/")) if pkg else repo_dir
    for build_name in ("BUILD.bazel", "BUILD"):
        build_path = os.path.join(pkg_dir, build_name)
        if not os.path.isfile(build_path):
            continue
        try:
            with open(build_path, encoding="utf-8") as fh:
                tree = ast.parse(fh.read(), filename=build_path)
        except (OSError, SyntaxError):
            continue
        for node in ast.walk(tree):
            if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                    and node.func.id == "talos_bundle"):
                continue
            kw = {k.arg: k.value for k in node.keywords}
            n_val, c_val = kw.get("name"), kw.get("config")
            if (isinstance(n_val, ast.Constant) and n_val.value == tgt
                    and isinstance(c_val, ast.Constant) and isinstance(c_val.value, str)):
                raw = c_val.value
                if raw.startswith("//"):
                    c_pkg, _, c_file = raw[2:].partition(":")
                    cand = os.path.join(repo_dir, *c_pkg.split("/"), c_file) if c_pkg else os.path.join(repo_dir, c_file)
                else:
                    cand = os.path.join(pkg_dir, raw.lstrip(":"))
                if os.path.isfile(cand):
                    return os.path.abspath(cand)
    direct = os.path.join(pkg_dir, "robot.toml")
    return os.path.abspath(direct) if os.path.isfile(direct) else None


def discover_robot_config(repo_dir: str, config_override: Optional[str] = None) -> str:
    """Resolve `robot.toml` from `--config`, `deploy.toml`, or workspace layout."""
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    if config_override:
        cand = config_override if os.path.isabs(config_override) else os.path.join(base_cwd, config_override)
        if not os.path.isfile(cand) and not os.path.isabs(config_override):
            alt = os.path.join(repo_dir, config_override)
            if os.path.isfile(alt):
                cand = alt
        if not os.path.isfile(cand):
            raise FileNotFoundError(f"robot config not found: {config_override}")
        return os.path.abspath(cand)

    try:
        deploy_raw, _ = config.load_deploy_toml(repo_dir)
    except ValueError:
        deploy_raw = {}
    bundles = deploy_raw.get("bundles") if isinstance(deploy_raw, dict) else None
    if isinstance(bundles, dict):
        for key in ("default", "no_studio"):
            target = bundles.get(key)
            if isinstance(target, str) and target:
                found = _bundle_config_from_build(repo_dir, target)
                if found:
                    return found

    for rel_path in (
        "robot.toml",
        os.path.join("main_processor", "configuration", "robot.toml"),
        os.path.join("configuration", "robot.toml"),
    ):
        cand = os.path.join(repo_dir, rel_path)
        if os.path.isfile(cand):
            return os.path.abspath(cand)

    if os.path.isdir(repo_dir):
        discovered = [
            os.path.abspath(os.path.join(repo_dir, e, "main_processor", "configuration", "robot.toml"))
            for e in sorted(os.listdir(repo_dir))
            if not e.startswith((".", "bazel-")) and e not in AUTO_DISCOVERY_SKIP_DIRS
            and os.path.isfile(os.path.join(repo_dir, e, "main_processor", "configuration", "robot.toml"))
        ]
        if len(discovered) == 1:
            return discovered[0]
        if len(discovered) > 1:
            shown = ", ".join(os.path.relpath(p, repo_dir) for p in discovered)
            raise ValueError(f"multiple robot configs found ({shown}); pass --config <path>")

    raise FileNotFoundError(f"no robot.toml found under {repo_dir}; pass --config <path>")


def _merge_tables(base: Dict[str, Any], over: Dict[str, Any]) -> Dict[str, Any]:
    out = dict(base)
    for k, v in over.items():
        out[k] = _merge_tables(out[k], v) if (isinstance(v, dict) and isinstance(out.get(k), dict)) else v
    return out


def _resolve_rel_path(base_file: str, rel_path: str) -> str:
    if os.path.isabs(rel_path):
        return rel_path
    return os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(base_file)), rel_path))


def _load_toml_file(path: str) -> Dict[str, Any]:
    if not os.path.isfile(path):
        raise FileNotFoundError(f"config file not found: {path}")
    with open(path, encoding="utf-8") as fh:
        return parse_toml(fh.read(), source=path)


def _flatten_subsystem_doc(doc: Dict[str, Any]) -> Dict[str, Any]:
    merged: Dict[str, Any] = {}
    header = doc.get("subsystem")
    if isinstance(header, dict):
        merged.update({k: v for k, v in header.items() if k not in ("name", "defaults")})
    merged.update({k: v for k, v in doc.items() if k != "subsystem"})
    return merged


def _load_subsystem_with_defaults(entry_defaults: Any, sub_path: Optional[str]) -> Dict[str, Any]:
    default_paths: List[str] = (
        [entry_defaults] if isinstance(entry_defaults, str)
        else [p for p in entry_defaults if isinstance(p, str)] if isinstance(entry_defaults, list)
        else []
    )
    sub_doc = _load_toml_file(sub_path) if sub_path is not None else None
    if sub_doc is not None and isinstance(sub_doc.get("subsystem"), dict) and "defaults" in sub_doc["subsystem"]:
        h_def = sub_doc["subsystem"]["defaults"]
        items = [h_def] if isinstance(h_def, str) else (h_def if isinstance(h_def, list) else [])
        default_paths.extend(_resolve_rel_path(sub_path, p) for p in items if isinstance(p, str))

    result: Dict[str, Any] = {}
    for def_path in default_paths:
        result = _merge_tables(result, _flatten_subsystem_doc(_load_toml_file(def_path)))
    if sub_doc is not None:
        result = _merge_tables(result, _flatten_subsystem_doc(sub_doc))
    return result


def _merge_manifest_entries(
    base_list: List[Dict[str, Any]], child_list: List[Dict[str, Any]], child_file: str,
) -> List[Dict[str, Any]]:
    merged = [dict(item) for item in base_list]
    by_name = {item["name"]: idx for idx, item in enumerate(merged) if isinstance(item.get("name"), str)}
    for raw in child_list:
        if not isinstance(raw, dict):
            continue
        item = dict(raw)
        name = item.get("name")
        if not isinstance(name, str) or not name:
            raise ValueError(f"{child_file}: [[subsystems]] entry missing 'name'")
        for key in ("path", "defaults"):
            val = item.get(key)
            if isinstance(val, str) and val:
                item[key] = _resolve_rel_path(child_file, val)
            elif isinstance(val, list):
                item[key] = [_resolve_rel_path(child_file, p) if isinstance(p, str) else p for p in val]
        if name in by_name:
            merged[by_name[name]].update(item)
        else:
            by_name[name] = len(merged)
            merged.append(item)
    return merged


def _load_robot_doc(
    config_path: str, stack: Set[str], depth: int = 0,
) -> Tuple[List[Dict[str, Any]], Dict[str, Dict[str, Any]]]:
    if depth > MAX_INCLUDE_DEPTH:
        raise ValueError(f"{config_path}: include nesting exceeds {MAX_INCLUDE_DEPTH}")
    real = os.path.realpath(config_path)
    if real in stack:
        raise ValueError(f"cyclic include involving {config_path}")
    next_stack = stack | {real}
    doc = _load_toml_file(config_path)
    manifest: List[Dict[str, Any]] = []
    inline_subs: Dict[str, Dict[str, Any]] = {}

    inc = doc.get("include")
    for item in ([inc] if isinstance(inc, str) else (inc if isinstance(inc, list) else [])):
        if isinstance(item, str) and item:
            inc_path = _resolve_rel_path(config_path, item)
            inc_manifest, inc_inline = _load_robot_doc(inc_path, next_stack, depth + 1)
            manifest = _merge_manifest_entries(manifest, inc_manifest, inc_path)
            for s_name, s_tbl in inc_inline.items():
                inline_subs[s_name] = _merge_tables(inline_subs.get(s_name, {}), s_tbl)

    raw_subs = doc.get("subsystems")
    if isinstance(raw_subs, list):
        manifest = _merge_manifest_entries(manifest, raw_subs, config_path)
    elif isinstance(raw_subs, dict):
        for s_name, s_tbl in raw_subs.items():
            if isinstance(s_tbl, dict):
                inline_subs[s_name] = _merge_tables(inline_subs.get(s_name, {}), s_tbl)
    return manifest, inline_subs


def load_robot_subsystems(config_path: str) -> List[Tuple[str, Dict[str, Any]]]:
    """Load effective `(subsystem_name, table)` pairs for `config_path`."""
    manifest, inline_subs = _load_robot_doc(config_path, set())
    ordered: List[Tuple[str, Dict[str, Any]]] = []
    seen: Set[str] = set()
    for entry in manifest:
        name = entry["name"]
        seen.add(name)
        sub_path = entry.get("path") if isinstance(entry.get("path"), str) else None
        table = _load_subsystem_with_defaults(entry.get("defaults"), sub_path)
        if name in inline_subs:
            table = _merge_tables(table, inline_subs[name])
        ordered.append((name, table))
    for name in sorted(inline_subs):
        if name not in seen:
            ordered.append((name, inline_subs[name]))
    return ordered


# --- Symbolic name resolution & control extraction ---------------------------

def resolve_button_id(raw: Any, context: str, *, allow_disabled: bool = False) -> Optional[int]:
    """Resolve an integer or symbolic Xbox button name to a 1-based button ID."""
    if isinstance(raw, bool):
        raise ValueError(f"{context}: invalid button value {raw!r}")
    if isinstance(raw, int):
        if allow_disabled and raw <= 0:
            return None
        if not (MIN_BUTTON_ID <= raw <= MAX_BUTTON_ID):
            raise ValueError(f"{context}: button {raw} out of range [{MIN_BUTTON_ID}, {MAX_BUTTON_ID}]")
        return raw
    if isinstance(raw, str):
        norm = raw.strip().upper().replace("-", "_").replace(" ", "_")
        if norm in XBOX_BUTTON_NAME_TO_ID:
            return XBOX_BUTTON_NAME_TO_ID[norm]
        raise ValueError(f"{context}: unknown button name {raw!r}")
    raise ValueError(f"{context}: unsupported button value {raw!r}")


def resolve_axis_id(raw: Any, context: str) -> int:
    """Resolve an integer or symbolic Xbox axis name to a 0-based axis index."""
    if isinstance(raw, bool):
        raise ValueError(f"{context}: invalid axis value {raw!r}")
    if isinstance(raw, int):
        if not (MIN_AXIS_ID <= raw <= MAX_AXIS_ID):
            raise ValueError(f"{context}: axis {raw} out of range [{MIN_AXIS_ID}, {MAX_AXIS_ID}]")
        return raw
    if isinstance(raw, str):
        norm = raw.strip().upper().replace("-", "_").replace(" ", "_")
        if norm in XBOX_AXIS_NAME_TO_ID:
            return XBOX_AXIS_NAME_TO_ID[norm]
        raise ValueError(f"{context}: unknown axis name {raw!r}")
    raise ValueError(f"{context}: unsupported axis value {raw!r}")


def _validate_int_range(raw: Any, lo: int, hi: int, context: str, label: str) -> int:
    if isinstance(raw, bool) or not isinstance(raw, int) or not (lo <= raw <= hi):
        raise ValueError(f"{context}: {label} {raw!r} must be in [{lo}, {hi}]")
    return raw


def _validate_pov_deg(raw: Any, context: str) -> int:
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise ValueError(f"{context}: POV angle {raw!r} must be an integer degree")
    if raw < 0 or raw >= FULL_CIRCLE_DEG or raw % POV_STEP_DEG != 0:
        raise ValueError(f"{context}: POV angle {raw} must be a multiple of {POV_STEP_DEG} in [0, {FULL_CIRCLE_DEG})")
    return raw


def _lookup_param(table: Dict[str, Any], sub_name: str, key: str) -> Tuple[bool, Any]:
    if key in table:
        return True, table[key]
    nested = table.get(sub_name)
    if isinstance(nested, dict) and key in nested:
        return True, nested[key]
    return False, None


def _format_assignments(tbl: Any) -> str:
    if not isinstance(tbl, dict) or not tbl:
        return "{}"
    parts: List[str] = []
    for k in sorted(tbl):
        v = tbl[k]
        if isinstance(v, bool):
            vs = "true" if v else "false"
        elif isinstance(v, float):
            vs = f"{v:g}"
        else:
            vs = repr(v) if isinstance(v, str) else str(v)
        parts.append(f"{k}={vs}")
    return "{ " + ", ".join(parts) + " }"


def _extract_driver_controls(name: str, table: Dict[str, Any]) -> List[ControlEntry]:
    if name != "driver" and not any(_lookup_param(table, name, k)[0] for k in DRIVER_CONTROL_KEYS):
        return []
    found_port, raw_port = _lookup_param(table, name, "port")
    if not found_port:
        found_port, raw_port = _lookup_param(table, name, "joystick_port")
    port = _validate_int_range(raw_port if found_port else 0, MIN_JOYSTICK_PORT, MAX_JOYSTICK_PORT, f"{name}.port", "port")

    entries: List[ControlEntry] = []
    for key, label in (("forward_axis_index", "drive forward"), ("strafe_axis_index", "drive strafe"), ("turn_axis_index", "drive turn")):
        present, raw = _lookup_param(table, name, key)
        if present:
            entries.append(ControlEntry(kind="axis", port=port, subsystem=name, action=label, axis_id=resolve_axis_id(raw, f"{name}.{key}")))

    for key, label in (("rezero_button_id", "rezero heading"), ("slow_mode_button_id", "slow mode"), ("robot_relative_button_id", "robot-relative drive")):
        present, raw = _lookup_param(table, name, key)
        if present:
            btn_id = resolve_button_id(raw, f"{name}.{key}", allow_disabled=True)
            if btn_id is not None:
                entries.append(ControlEntry(kind="button", port=port, subsystem=name, action=label, button_id=btn_id))
    return entries


def _resolve_auto_direction_deg(name: str, table: Dict[str, Any], idx_key: str, deg_key: str, default_dir: int) -> int:
    has_idx, raw_idx = _lookup_param(table, name, idx_key)
    has_deg, raw_deg = _lookup_param(table, name, deg_key)
    deg_idx = _validate_int_range(raw_idx, 0, POV_DIRECTION_COUNT - 1, f"{name}.{idx_key}", "POV direction index") * POV_STEP_DEG if has_idx else None
    deg_val = _validate_pov_deg(raw_deg, f"{name}.{deg_key}") if has_deg else None
    if deg_idx is not None and deg_val is not None and deg_idx != deg_val:
        raise ValueError(f"{name}: {idx_key}={raw_idx} ({deg_idx} deg) conflicts with {deg_key}={raw_deg}")
    return deg_val if deg_val is not None else (deg_idx if deg_idx is not None else default_dir * POV_STEP_DEG)


def _extract_autonomous_controls(name: str, table: Dict[str, Any]) -> List[ControlEntry]:
    if name != "autonomous" and not any(_lookup_param(table, name, k)[0] for k in AUTO_SELECTION_KEYS):
        return []
    found_port, raw_port = _lookup_param(table, name, "selection_port")
    if not found_port:
        found_port, raw_port = _lookup_param(table, name, "selection_port_index")
    port = _validate_int_range(raw_port if found_port else DEFAULT_AUTO_SELECTION_PORT, MIN_JOYSTICK_PORT, MAX_JOYSTICK_PORT, f"{name}.selection_port", "port")
    found_pov, raw_pov = _lookup_param(table, name, "selection_pov_index")
    pov_index = _validate_int_range(raw_pov if found_pov else DEFAULT_AUTO_SELECTION_POV_INDEX, MIN_POV_INDEX, MAX_POV_INDEX, f"{name}.selection_pov_index", "pov_index")
    next_deg = _resolve_auto_direction_deg(name, table, "selection_next_direction_index", "selection_next_deg", DEFAULT_AUTO_NEXT_DIR_INDEX)
    prev_deg = _resolve_auto_direction_deg(name, table, "selection_previous_direction_index", "selection_previous_deg", DEFAULT_AUTO_PREVIOUS_DIR_INDEX)
    return [
        ControlEntry(kind="pov", port=port, subsystem=name, action="select next auto routine", pov_index=pov_index, pov_deg=next_deg),
        ControlEntry(kind="pov", port=port, subsystem=name, action="select previous auto routine", pov_index=pov_index, pov_deg=prev_deg),
    ]


def _format_teleop_action(binding: Dict[str, Any]) -> Tuple[str, Optional[str]]:
    radio = binding.get("radio_group")
    radio_str = str(radio) if isinstance(radio, str) and radio else None
    suffix = f" [radio: {radio_str}]" if radio_str else ""
    for key in ("on_press", "while_held", "on_toggle"):
        if key in binding:
            return f"{key} {_format_assignments(binding[key])}{suffix}", radio_str
    if "field" in binding:
        field_name = str(binding["field"])
        scale = binding.get("scale")
        if isinstance(scale, (int, float)) and not isinstance(scale, bool):
            return f"{field_name} (scale={scale:g})", None
        return field_name, None
    return "(unspecified action)", radio_str


def _extract_teleop_controls(name: str, table: Dict[str, Any]) -> List[ControlEntry]:
    teleop = table.get("teleop")
    bindings = teleop.get("bindings") if isinstance(teleop, dict) else None
    if not isinstance(bindings, list):
        return []
    entries: List[ControlEntry] = []
    for idx, b in enumerate(bindings):
        if not isinstance(b, dict):
            continue
        ctx = f"{name}.teleop.bindings[{idx}]"
        port = _validate_int_range(b.get("port", 0), MIN_JOYSTICK_PORT, MAX_JOYSTICK_PORT, f"{ctx}.port", "port")
        mod_id = resolve_button_id(b["modifier_button"], f"{ctx}.modifier_button") if "modifier_button" in b else None
        action, radio_group = _format_teleop_action(b)
        if "button" in b:
            entries.append(ControlEntry(
                kind="button", port=port, subsystem=name, action=action,
                button_id=resolve_button_id(b["button"], f"{ctx}.button"),
                modifier_button_id=mod_id, radio_group=radio_group,
            ))
        elif "pov" in b:
            entries.append(ControlEntry(
                kind="pov", port=port, subsystem=name, action=action,
                pov_index=_validate_int_range(b.get("pov_index", 0), MIN_POV_INDEX, MAX_POV_INDEX, f"{ctx}.pov_index", "pov_index"),
                pov_deg=_validate_pov_deg(b["pov"], f"{ctx}.pov"),
                modifier_button_id=mod_id, radio_group=radio_group,
            ))
        elif "axis" in b:
            threshold: Optional[float] = None
            if "threshold" in b:
                raw_t = b["threshold"]
                if isinstance(raw_t, bool) or not isinstance(raw_t, (int, float)) or not math.isfinite(float(raw_t)):
                    raise ValueError(f"{ctx}.threshold must be a finite number")
                threshold = float(raw_t)
                action = f"[{'>=' if threshold > 0 else '<='} {threshold:g}] {action}"
            entries.append(ControlEntry(
                kind="axis", port=port, subsystem=name, action=action,
                axis_id=resolve_axis_id(b["axis"], f"{ctx}.axis"),
                threshold=threshold, modifier_button_id=mod_id, radio_group=radio_group,
            ))
    return entries


def extract_controls(subsystems: List[Tuple[str, Dict[str, Any]]]) -> List[ControlEntry]:
    """Extract all operator controls from loaded subsystems."""
    entries: List[ControlEntry] = []
    for name, table in subsystems:
        entries.extend(_extract_driver_controls(name, table))
        entries.extend(_extract_autonomous_controls(name, table))
        entries.extend(_extract_teleop_controls(name, table))
    return entries


# --- Collision detection & formatting ----------------------------------------

def format_button_label(button_id: int) -> str:
    sym = XBOX_BUTTON_NAMES.get(button_id)
    return f"Button {button_id} ({sym})" if sym else f"Button {button_id}"


def format_axis_label(axis_id: int) -> str:
    sym = XBOX_AXIS_NAMES.get(axis_id)
    return f"Axis {axis_id} ({sym})" if sym else f"Axis {axis_id}"


def format_pov_label(pov_index: int, pov_deg: int) -> str:
    compass = POV_COMPASS_LABELS.get(pov_deg)
    return f"POV {pov_index} @ {pov_deg}° ({compass})" if compass else f"POV {pov_index} @ {pov_deg}°"


def format_trigger_label(entry: ControlEntry) -> str:
    if entry.kind == "button":
        assert entry.button_id is not None
        base = format_button_label(entry.button_id)
    elif entry.kind == "pov":
        assert entry.pov_index is not None and entry.pov_deg is not None
        base = format_pov_label(entry.pov_index, entry.pov_deg)
    else:
        assert entry.axis_id is not None
        base = format_axis_label(entry.axis_id)
    if entry.modifier_button_id is not None:
        return f"{format_button_label(entry.modifier_button_id)} + {base}"
    return base


def find_collisions(entries: List[ControlEntry]) -> List[Collision]:
    """Detect button and POV collisions across all extracted controls."""
    button_groups: Dict[Tuple[int, int, Optional[int]], List[ControlEntry]] = {}
    pov_groups: Dict[Tuple[int, int, int, Optional[int]], List[ControlEntry]] = {}
    for entry in entries:
        if entry.kind == "button" and entry.button_id is not None:
            button_groups.setdefault((entry.port, entry.button_id, entry.modifier_button_id), []).append(entry)
        elif entry.kind == "pov" and entry.pov_index is not None and entry.pov_deg is not None:
            pov_groups.setdefault((entry.port, entry.pov_index, entry.pov_deg, entry.modifier_button_id), []).append(entry)

    collisions: List[Collision] = []
    for key in sorted(button_groups, key=lambda k: (k[0], k[1], k[2] or 0)):
        group = button_groups[key]
        if len(group) > 1:
            collisions.append(Collision("button", key[0], format_trigger_label(group[0]), tuple(group)))
    for key in sorted(pov_groups, key=lambda k: (k[0], k[1], k[2], k[3] or 0)):
        group = pov_groups[key]
        if len(group) > 1:
            collisions.append(Collision("pov", key[0], format_trigger_label(group[0]), tuple(group)))
    return collisions


def render_controls_report(
    config_display: str, subsystem_count: int, entries: List[ControlEntry], collisions: List[Collision],
) -> str:
    """Format the grouped controls map and any collision diagnostics."""
    lines = [f"Controls map: {config_display} ({subsystem_count} subsystem(s), {len(entries)} binding(s))"]
    if not entries:
        lines.append("  (no operator controls configured)")
    else:
        by_port: Dict[int, List[ControlEntry]] = {}
        for entry in entries:
            by_port.setdefault(entry.port, []).append(entry)
        trig_w = max(len(format_trigger_label(e)) for e in entries)
        sub_w = max(len(e.subsystem) for e in entries)
        for port in sorted(by_port):
            lines.extend(["", f"Port {port}:"])
            pe = by_port[port]
            groups = (
                ("Axes", sorted((e for e in pe if e.kind == "axis"), key=lambda e: (e.axis_id or 0, e.modifier_button_id or 0, e.subsystem, e.action))),
                ("Buttons", sorted((e for e in pe if e.kind == "button"), key=lambda e: (e.button_id or 0, e.modifier_button_id or 0, e.subsystem, e.action))),
                ("POV", sorted((e for e in pe if e.kind == "pov"), key=lambda e: (e.pov_index or 0, e.pov_deg or 0, e.modifier_button_id or 0, e.subsystem, e.action))),
            )
            for heading, group in groups:
                if group:
                    lines.append(f"  {heading}:")
                    for e in group:
                        lines.append(f"    {format_trigger_label(e).ljust(trig_w)}  {e.subsystem.ljust(sub_w)}  {e.action}")

    lines.append("")
    if collisions:
        lines.append(f"Collisions ({len(collisions)}):")
        for col in collisions:
            lines.append(f"  COLLISION Port {col.port}, {col.label}:")
            for e in col.entries:
                lines.append(f"    - {e.subsystem}: {e.action}")
    else:
        lines.append("No control collisions detected.")
    return "\n".join(lines) + "\n"


def cmd_controls(args: argparse.Namespace, repo_dir: str) -> int:
    """Entry point for `./robot controls [--config <path>]`."""
    config_path = discover_robot_config(repo_dir, config_override=args.config)
    subsystems = load_robot_subsystems(config_path)
    entries = extract_controls(subsystems)
    collisions = find_collisions(entries)
    try:
        display = os.path.relpath(config_path, os.path.abspath(repo_dir))
        if display.startswith(".."):
            display = config_path
    except ValueError:
        display = config_path

    sys.stdout.write(render_controls_report(display, len(subsystems), entries, collisions))
    sys.stdout.flush()
    if collisions:
        config.fail(f"{len(collisions)} control collision(s) detected")
        return 1
    return 0
