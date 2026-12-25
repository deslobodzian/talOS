#!/usr/bin/env python3
"""Converts version 1 `.path.json` files to version 2, the centre-origin field frame.

    convert_path_to_field_centre.py --length-m <m> --width-m <m> <file>...

Version 1 drew paths from the Blue alliance's corner with +X toward Red.
Version 2 is the centre-origin field frame: origin at the field centre, +X toward
the Blue alliance wall. The two differ by a half turn, so the path on the
carpet is unchanged. The dimensions are those the path was drawn on ([field]
length_m and width_m in robot.toml).

Each file is rewritten in place, numbers only: key order, spacing and unknown
keys are kept. All files are checked before any is written; a file that is not
version 1 is an error, so a second run cannot turn a path twice.
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path

_DECIMALS = 6
_NUMBER = r"-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?"
_X_KEYS = r"(?:entry_|exit_)?x_m"
_Y_KEYS = r"(?:entry_|exit_)?y_m"
_ANGLE_KEYS = r"(?:yaw|heading|tangent)_rad"


def _format(value: float) -> str:
    text = f"{value:.{_DECIMALS}f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _half_turn(angle_rad: float) -> float:
    return math.remainder(angle_rad + math.pi, 2.0 * math.pi)


def convert(text: str, length_m: float, width_m: float) -> str:
    """Returns the version 2 text of a version 1 path."""
    document = json.loads(text)
    version = document.get("version") if isinstance(document, dict) else None
    if version != 1 or isinstance(version, bool):
        raise ValueError(f"expected a version 1 path, got version {version!r}")

    def replace(keys: str, change, source: str) -> str:
        return re.sub(
            rf'("{keys}"\s*:\s*)({_NUMBER})',
            lambda m: m[1] + _format(change(float(m[2]))),
            source,
        )

    out = replace(_X_KEYS, lambda v: length_m / 2.0 - v, text)
    out = replace(_Y_KEYS, lambda v: width_m / 2.0 - v, out)
    out = replace(_ANGLE_KEYS, _half_turn, out)
    out = re.sub(
        r'("allowed_headings_rad"\s*:\s*\[)([^\]]*)(\])',
        lambda m: m[1]
        + re.sub(_NUMBER, lambda n: _format(_half_turn(float(n[0]))), m[2])
        + m[3],
        out,
    )
    out, count = re.subn(r'("version"\s*:\s*)1\b', r"\g<1>2", out, count=1)
    if count != 1 or json.loads(out).get("version") != 2:
        raise ValueError("could not update the version")
    return out


def _dimension(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value > 0.0):
        raise argparse.ArgumentTypeError("must be finite and above 0")
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--length-m", type=_dimension, required=True)
    parser.add_argument("--width-m", type=_dimension, required=True)
    parser.add_argument("files", nargs="+", type=Path)
    args = parser.parse_args()
    converted = []
    for path in args.files:
        try:
            text = path.read_text(encoding="utf-8")
            converted.append((path, convert(text, args.length_m, args.width_m)))
        except (OSError, ValueError) as error:
            print(f"{path}: {error}", file=sys.stderr)
            return 1
    for path, text in converted:
        path.write_text(text, encoding="utf-8")
        print(f"converted {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
