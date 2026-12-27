"""Validated parameter-reading helpers for Python talOS nodes.

Counterpart of `talOS/node/params.h`. Built strictly on `node.param` /
`node.optional_param` so every call registers its key with `--describe`
(REQ-DEV-03) and formats validation errors identically across subsystems.
"""

from __future__ import annotations

import math
from typing import Any, NoReturn

# Phoenix 6 TalonFX / TalonFXS motor controllers expose three closed-loop gain
# slots (0, 1, 2), matching `hardware::MotorConfig::slots`.
MAX_SLOT_INDEX = 2

_US_PER_S = 1_000_000.0
_MAX_INT64_NS = (1 << 63) - 1
_MAX_DURATION_US = _MAX_INT64_NS // 1000
_REQUIRED = object()


def param_error(node: Any, key: str, problem: str) -> NoReturn:
    """Raises ValueError in the canonical talOS parameter error format."""
    name = node.name
    raise ValueError(
        f"{name}: parameter '{key}' {problem} in [subsystems.{name}]"
    )


def _as_finite_float(node: Any, key: str, value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        param_error(node, key, "must be a number")
    result = float(value)
    if not math.isfinite(result):
        param_error(node, key, "must be finite")
    return result


def _as_int(node: Any, key: str, value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        param_error(node, key, "must be an integer")
    return value


def _read_float_raw(node: Any, key: str, fallback: Any) -> float:
    if fallback is _REQUIRED:
        raw = node.param(key)
    else:
        raw = node.optional_param(key, float)
        if raw is None:
            raw = fallback
    return _as_finite_float(node, key, raw)


def _read_int_raw(node: Any, key: str, fallback: Any) -> int:
    if fallback is _REQUIRED:
        raw = node.param(key)
    else:
        raw = node.optional_param(key, int)
        if raw is None:
            raw = fallback
    return _as_int(node, key, raw)


def read_finite(node: Any, key: str, fallback: Any = _REQUIRED) -> float:
    return _read_float_raw(node, key, fallback)


def read_positive(node: Any, key: str, fallback: Any = _REQUIRED) -> float:
    value = _read_float_raw(node, key, fallback)
    if not (value > 0.0):
        param_error(node, key, "must be > 0")
    return value


def read_non_negative(node: Any, key: str, fallback: Any = _REQUIRED) -> float:
    value = _read_float_raw(node, key, fallback)
    if not (value >= 0.0):
        param_error(node, key, "must be >= 0")
    return value


def read_non_zero(node: Any, key: str, fallback: Any = _REQUIRED) -> float:
    value = _read_float_raw(node, key, fallback)
    if value == 0.0:
        param_error(node, key, "must be nonzero")
    return value


def read_in_range(
    node: Any,
    key: str,
    min_value: float,
    max_value: float,
    fallback: Any = _REQUIRED,
) -> float:
    if (
        isinstance(min_value, bool)
        or isinstance(max_value, bool)
        or not math.isfinite(min_value)
        or not math.isfinite(max_value)
        or min_value > max_value
    ):
        param_error(node, key, "has invalid range bounds")
    value = _read_float_raw(node, key, fallback)
    if value < min_value or value > max_value:
        param_error(node, key, f"must be within [{min_value:g}, {max_value:g}]")
    return value


def read_optional_finite(node: Any, key: str) -> float | None:
    raw = node.optional_param(key, float)
    if raw is None:
        return None
    return _as_finite_float(node, key, raw)


def read_optional_positive(node: Any, key: str) -> float | None:
    raw = node.optional_param(key, float)
    if raw is None:
        return None
    value = _as_finite_float(node, key, raw)
    if not (value > 0.0):
        param_error(node, key, "must be > 0")
    return value


def read_positive_int(node: Any, key: str, fallback: Any = _REQUIRED) -> int:
    value = _read_int_raw(node, key, fallback)
    if value <= 0:
        param_error(node, key, "must be > 0")
    return value


def read_non_negative_int(
    node: Any, key: str, fallback: Any = _REQUIRED
) -> int:
    value = _read_int_raw(node, key, fallback)
    if value < 0:
        param_error(node, key, "must be >= 0")
    return value


def read_bounded_int(
    node: Any,
    key: str,
    min_value: int,
    max_value: int,
    fallback: Any = _REQUIRED,
) -> int:
    if (
        isinstance(min_value, bool)
        or isinstance(max_value, bool)
        or min_value > max_value
    ):
        param_error(node, key, "has invalid range bounds")
    value = _read_int_raw(node, key, fallback)
    if value < min_value or value > max_value:
        param_error(node, key, f"must be within [{min_value}, {max_value}]")
    return value


def read_slot(node: Any, key: str, fallback: Any = _REQUIRED) -> int:
    value = _read_int_raw(node, key, fallback)
    if value < 0 or value > MAX_SLOT_INDEX:
        param_error(node, key, "must be 0, 1, or 2")
    return value


def read_non_empty_string(
    node: Any, key: str, fallback: Any = _REQUIRED
) -> str:
    if fallback is _REQUIRED:
        raw = node.param(key)
    else:
        raw = node.optional_param(key, str)
        if raw is None:
            raw = fallback
    if not isinstance(raw, str):
        param_error(node, key, "must be a string")
    if not raw:
        param_error(node, key, "must not be empty")
    return raw


def read_micros_s(node: Any, key: str, fallback_us: Any = _REQUIRED) -> float:
    """Reads an integer microsecond parameter >= 0 and returns float seconds."""
    us = _read_int_raw(node, key, fallback_us)
    if us < 0:
        param_error(node, key, "must be >= 0")
    if us > _MAX_DURATION_US:
        param_error(node, key, "is out of range")
    return us / _US_PER_S


class Params:
    """Validated parameter reader scoped to a node's table or nested prefix."""

    def __init__(self, node: Any, prefix: str = "") -> None:
        self._node = node
        self._prefix = prefix.rstrip(".")

    def section(self, sub: str) -> Params:
        return Params(self._node, self.key(sub))

    def key(self, k: str) -> str:
        if not self._prefix:
            return k
        if not k:
            return self._prefix
        return f"{self._prefix}.{k}"

    def get(self, k: str, fallback: Any = _REQUIRED) -> Any:
        if fallback is _REQUIRED:
            return self._node.param(self.key(k))
        return self._node.param(self.key(k), fallback)

    def optional(self, k: str, param_type: Any = None) -> Any | None:
        return self._node.optional_param(self.key(k), param_type)

    def finite(self, k: str, fallback: Any = _REQUIRED) -> float:
        return read_finite(self._node, self.key(k), fallback)

    def positive(self, k: str, fallback: Any = _REQUIRED) -> float:
        return read_positive(self._node, self.key(k), fallback)

    def non_negative(self, k: str, fallback: Any = _REQUIRED) -> float:
        return read_non_negative(self._node, self.key(k), fallback)

    def non_zero(self, k: str, fallback: Any = _REQUIRED) -> float:
        return read_non_zero(self._node, self.key(k), fallback)

    def in_range(
        self,
        k: str,
        min_value: float,
        max_value: float,
        fallback: Any = _REQUIRED,
    ) -> float:
        return read_in_range(
            self._node, self.key(k), min_value, max_value, fallback
        )

    def optional_finite(self, k: str) -> float | None:
        return read_optional_finite(self._node, self.key(k))

    def optional_positive(self, k: str) -> float | None:
        return read_optional_positive(self._node, self.key(k))

    def positive_int(self, k: str, fallback: Any = _REQUIRED) -> int:
        return read_positive_int(self._node, self.key(k), fallback)

    def non_negative_int(self, k: str, fallback: Any = _REQUIRED) -> int:
        return read_non_negative_int(self._node, self.key(k), fallback)

    def bounded_int(
        self,
        k: str,
        min_value: int,
        max_value: int,
        fallback: Any = _REQUIRED,
    ) -> int:
        return read_bounded_int(
            self._node, self.key(k), min_value, max_value, fallback
        )

    def slot(self, k: str, fallback: Any = _REQUIRED) -> int:
        return read_slot(self._node, self.key(k), fallback)

    def non_empty_string(self, k: str, fallback: Any = _REQUIRED) -> str:
        return read_non_empty_string(self._node, self.key(k), fallback)

    def micros_s(self, k: str, fallback_us: Any = _REQUIRED) -> float:
        return read_micros_s(self._node, self.key(k), fallback_us)

    def fail(self, k: str, problem: str) -> NoReturn:
        param_error(self._node, self.key(k), problem)
