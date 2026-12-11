"""Declarative reflection-backed target-lane actions (talos::DynamicActions).

Framework-internal module re-exported by talos.devices and talos.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import ctypes
import dataclasses
import enum
import json
from typing import TYPE_CHECKING, Any

from talos import _abi
from talos._abi import lib

if TYPE_CHECKING:
    from talos import Node


class DynamicCompareOp(enum.IntEnum):
    """Comparison operator for DynamicActions `until` conditions."""
    EQUALS = _abi.DYNAMIC_COMPARE_EQUALS
    NOT_EQUALS = _abi.DYNAMIC_COMPARE_NOT_EQUALS
    AT_LEAST = _abi.DYNAMIC_COMPARE_AT_LEAST
    AT_MOST = _abi.DYNAMIC_COMPARE_AT_MOST


@dataclasses.dataclass(frozen=True)
class DynamicUntilSpec:
    """Completion condition watched by a DynamicActions entry."""
    field: str
    value: object
    op: DynamicCompareOp | str | int = DynamicCompareOp.EQUALS
    topic: str = ""


@dataclasses.dataclass(frozen=True)
class DynamicActionSpec:
    """One declarative target-lane action for DynamicActions."""
    name: str
    subsystem: str
    target: Mapping[str, Any]
    source: str = "auto"
    defaults: Mapping[str, Any] = dataclasses.field(default_factory=dict)
    until: DynamicUntilSpec | Mapping[str, Any] | None = None


def _normalize_dynamic_until(until):
    if until is None:
        return None
    if isinstance(until, dict):
        out = dict(until)
    elif dataclasses.is_dataclass(until) and not isinstance(until, type):
        out = {
            "topic": until.topic,
            "field": until.field,
            "op": until.op,
            "value": until.value,
        }
    else:
        raise TypeError(
            "until must be a DynamicUntilSpec, dict, or None, got "
            f"{type(until).__name__}")
    if "op" in out and isinstance(out["op"], DynamicCompareOp):
        out["op"] = int(out["op"])
    return out


def _serialize_dynamic_specs(specs):
    if isinstance(specs, (str, bytes, bytearray, dict)):
        raise TypeError(
            "specs must be a sequence of DynamicActionSpec or dict, got "
            f"{type(specs).__name__}")
    items = []
    for spec in specs:
        if isinstance(spec, dict):
            entry = dict(spec)
        elif dataclasses.is_dataclass(spec) and not isinstance(spec, type):
            entry = {
                "name": spec.name,
                "subsystem": spec.subsystem,
                "source": spec.source,
                "target": dict(spec.target),
                "defaults": dict(spec.defaults),
                "until": spec.until,
            }
        else:
            raise TypeError(
                "each spec must be a DynamicActionSpec or dict, got "
                f"{type(spec).__name__}")
        if "until" in entry:
            entry["until"] = _normalize_dynamic_until(entry["until"])
        items.append(entry)
    return json.dumps(items, allow_nan=False)


class DynamicActions:
    """Declarative target-lane actions and `until` watches
    (talos::DynamicActions in talOS/devices/dynamic_action.h).

    Takes a sequence of DynamicActionSpec dataclasses or dicts with keys
    `name`, `subsystem`, `target`, and optional `source` ("auto"), `defaults`,
    and `until` (`topic`, `field`, `op`, `value`). All schema validation,
    payload encoding, lane opening, and subscription setup happen in __init__.
    """

    def __init__(
        self,
        node: Node,
        specs: Sequence[DynamicActionSpec | Mapping[str, Any]],
    ) -> None:
        self._owner = node
        specs_json = _serialize_dynamic_specs(specs)
        self._index = _abi.index(lib.talos_dynamic_actions_open(
            self._node, _abi.encode(specs_json)))
        self._found_out = ctypes.c_int64(-1)

    @property
    def _node(self):
        return self._owner._handle

    @property
    def bound(self) -> bool:
        """True once bound against a non-null DeclaredGraph (False in Pass 1
        or when constructed with empty specs)."""
        return _abi.boolean(lib.talos_dynamic_actions_bound(
            self._node, self._index))

    @property
    def action_count(self) -> int:
        return _abi.index(lib.talos_dynamic_actions_action_count(
            self._node, self._index))

    @property
    def lane_count(self) -> int:
        return _abi.index(lib.talos_dynamic_actions_lane_count(
            self._node, self._index))

    def lane_of(self, action_index: int) -> int:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.index(lib.talos_dynamic_actions_lane_of(
            self._node, self._index, idx))

    def find_action(self, name: str) -> int | None:
        found = _abi.ok(lib.talos_dynamic_actions_find_action(
            self._node, self._index, _abi.encode(name),
            ctypes.byref(self._found_out)))
        return self._found_out.value if found else None

    def find_lane(self, subsystem: str, source: str = "auto") -> int | None:
        found = _abi.ok(lib.talos_dynamic_actions_find_lane(
            self._node, self._index, _abi.encode(subsystem),
            _abi.encode(source), ctypes.byref(self._found_out)))
        return self._found_out.value if found else None

    def send(self, action_index: int) -> bool:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.boolean(lib.talos_dynamic_actions_send(
            self._node, self._index, idx))

    def release_lane(self, lane_index: int) -> bool:
        idx = _abi.check_int(lane_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "lane_index")
        return _abi.boolean(lib.talos_dynamic_actions_release_lane(
            self._node, self._index, idx))

    def release_action(self, action_index: int) -> bool:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.boolean(lib.talos_dynamic_actions_release_action(
            self._node, self._index, idx))

    def release_all(self) -> None:
        _abi.ok(lib.talos_dynamic_actions_release_all(
            self._node, self._index))

    def has_until(self, action_index: int) -> bool:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.boolean(lib.talos_dynamic_actions_has_until(
            self._node, self._index, idx))

    def until_fresh(self, action_index: int) -> bool:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.boolean(lib.talos_dynamic_actions_until_fresh(
            self._node, self._index, idx))

    def until_satisfied(self, action_index: int) -> bool:
        idx = _abi.check_int(action_index, _abi.INT64_MIN, _abi.INT64_MAX,
                             "action_index")
        return _abi.boolean(lib.talos_dynamic_actions_until_satisfied(
            self._node, self._index, idx))
