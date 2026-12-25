"""Checked units for Python nodes, the counterpart of talOS/units/units.h.

    from talos.units import deg, inch, rpm

    self.arm.set_goal(45 * deg)        # C++: set_goal(45_deg)
    self.flywheel.set_goal(3000 * rpm)
    self.elevator.set_goal(24 * inch)  # needs travel_per_rot_m
    self.arm.set_goal(3 * volt)        # TypeError: expected an Angle, got ...

    self.arm.position.to(deg)          # a plain float, in degrees

A plain float is still taken, in the unit the parameter names (position_rot,
velocity_rps). C++ checks units at compile time; Python checks them when the
line runs, and a type checker catches the same mistakes before that.
"""

from __future__ import annotations

import math
from typing import TypeVar, Union

_Q = TypeVar("_Q", bound="Quantity")


class Quantity:
    """An immutable value of one kind, stored in the kind's base unit."""
    __slots__ = ("_base",)
    _BASE_UNIT = ""

    def __init__(self, base: float) -> None:
        object.__setattr__(self, "_base", float(base))

    def __setattr__(self, name, value):
        raise AttributeError(f"{type(self).__name__} is immutable")

    def to(self: _Q, unit: _Q) -> float:
        """This value as a plain float in `unit`: angle.to(deg)."""
        return self._base / self._same_kind(unit)

    def _same_kind(self, other):
        if type(other) is not type(self):
            raise TypeError(f"expected {_article(type(self))}, "
                            f"got {_describe(other)}")
        return other._base

    def __mul__(self: _Q, scale: float) -> _Q:
        if isinstance(scale, Quantity):
            return NotImplemented
        return type(self)(self._base * scale)

    __rmul__ = __mul__

    def __truediv__(self: _Q, scale: float) -> _Q:
        if isinstance(scale, Quantity):
            return NotImplemented
        return type(self)(self._base / scale)

    def __add__(self: _Q, other: _Q) -> _Q:
        return type(self)(self._base + self._same_kind(other))

    def __sub__(self: _Q, other: _Q) -> _Q:
        return type(self)(self._base - self._same_kind(other))

    def __neg__(self: _Q) -> _Q:
        return type(self)(-self._base)

    def __abs__(self: _Q) -> _Q:
        return type(self)(abs(self._base))

    def __eq__(self, other) -> bool:
        if type(other) is not type(self):
            return NotImplemented
        return self._base == other._base

    def __lt__(self: _Q, other: _Q) -> bool:
        return self._base < self._same_kind(other)

    def __le__(self: _Q, other: _Q) -> bool:
        return self._base <= self._same_kind(other)

    def __hash__(self) -> int:
        return hash((type(self), self._base))

    def __repr__(self) -> str:
        return f"{self._base:g} {self._BASE_UNIT}"


class Angle(Quantity):
    __slots__ = ()
    _BASE_UNIT = "rot"


class AngularVelocity(Quantity):
    __slots__ = ()
    _BASE_UNIT = "rot/s"


class Length(Quantity):
    __slots__ = ()
    _BASE_UNIT = "m"


class Voltage(Quantity):
    __slots__ = ()
    _BASE_UNIT = "V"


class Current(Quantity):
    __slots__ = ()
    _BASE_UNIT = "A"


_DEG_PER_ROT = 360.0
_RAD_PER_ROT = 2.0 * math.pi
_S_PER_MIN = 60.0
_M_PER_INCH = 0.0254
_INCH_PER_FT = 12.0
_CM_PER_M = 100.0
_MM_PER_M = 1000.0

rot = Angle(1.0)
deg = Angle(1.0 / _DEG_PER_ROT)
rad = Angle(1.0 / _RAD_PER_ROT)
rps = AngularVelocity(1.0)
rpm = AngularVelocity(1.0 / _S_PER_MIN)
deg_per_s = AngularVelocity(1.0 / _DEG_PER_ROT)
rad_per_s = AngularVelocity(1.0 / _RAD_PER_ROT)
meter = Length(1.0)
cm = Length(1.0 / _CM_PER_M)
mm = Length(1.0 / _MM_PER_M)
inch = Length(_M_PER_INCH)
ft = Length(_INCH_PER_FT * _M_PER_INCH)
volt = Voltage(1.0)
amp = Current(1.0)


# What a setter takes: a plain number in its base unit, or a quantity.
AngleLike = Union[float, Angle]
VelocityLike = Union[float, AngularVelocity]
VoltageLike = Union[float, Voltage]
CurrentLike = Union[float, Current]


def _article(kind) -> str:
    return ("an " if kind.__name__[0] in "AEIOU" else "a ") + kind.__name__


def _describe(value) -> str:
    if isinstance(value, Quantity):
        return f"{_article(type(value))} ({value!r})"
    return f"{type(value).__name__} {value!r}"


def base_value(value: float | Quantity, kind: type[Quantity]) -> float:
    """`value` in `kind`'s base unit: a `kind` converted, a plain number as it
    is. Any other quantity is a TypeError naming both kinds."""
    if type(value) is kind:
        return value._base
    if isinstance(value, Quantity):
        raise TypeError(f"expected {_article(kind)}, got {_describe(value)}")
    return value
