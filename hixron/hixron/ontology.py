"""Ontology of the objects and the people around the robot.

A CSV file with one row per object. ``c_map_x`` and ``c_map_y`` are the centre
of its box in the map frame, ``d_map_x`` and ``d_map_y`` the full side lengths
in metres. The label of a person starts with ``human``.
"""

from __future__ import annotations

import csv
import math
from collections.abc import Iterator
from dataclasses import dataclass, replace
from pathlib import Path


@dataclass(frozen=True)
class ObjectEntry:
    """One object: a row of ``ontology.csv``."""

    id: int
    label: str
    #: centre of the box in the map frame, in metres
    cx: float
    cy: float
    #: full side lengths of the box, in metres
    dx: float
    dy: float
    #: name of the object in the simulator
    name: str = ""
    #: whether a person can move it
    movable: bool = False
    #: the sides to which it can be moved, out of ``"r"``, ``"l"``, ``"t"`` and ``"b"``
    free_sides: tuple[str, ...] = ()

    @property
    def human(self) -> bool:
        return self.label.startswith("human")

    @property
    def wall(self) -> bool:
        return self.label.startswith("wall")

    def distance(self, x: float, y: float) -> float:
        """Distance in metres from a point to the box of the object, 0 inside it."""
        return math.hypot(max(0.0, abs(x - self.cx) - self.dx / 2), max(0.0, abs(y - self.cy) - self.dy / 2))


@dataclass(frozen=True)
class Ontology:
    """The objects of one environment."""

    objects: tuple[ObjectEntry, ...]

    def __iter__(self) -> Iterator[ObjectEntry]:
        return iter(self.objects)

    def by_id(self, object_id: int) -> ObjectEntry:
        for o in self.objects:
            if o.id == object_id:
                return o
        raise KeyError(object_id)

    def by_name(self, name: str) -> ObjectEntry | None:
        """The object with this name in the simulator, or ``None``."""
        return next((o for o in self.objects if o.name == name), None)

    def shifted(self, dx: float, dy: float) -> Ontology:
        """The same objects in a frame whose origin is moved by ``(-dx, -dy)``."""
        return Ontology(tuple(replace(o, cx=o.cx + dx, cy=o.cy + dy) for o in self.objects))


ALL_SIDES = ("r", "l", "t", "b")
#: the side on which a chair leaves its table, by the side it faces
_AWAY = {"r": "l", "l": "r", "t": "b", "b": "t"}


def _free_sides(row: dict[str, str]) -> tuple[str, ...]:
    """A chair under a table can only be drawn out. Any other movable object moves in all directions."""
    if row["movability"] != "1":
        return ()
    if row["under_table"] == "y":
        return (_AWAY[row["orientation"]],)
    return ALL_SIDES


def load_ontology(path: Path) -> Ontology:
    """Read an ontology from its CSV file."""
    with open(path, newline="") as fh:
        return Ontology(tuple(
            ObjectEntry(id=int(r["ID"]), label=r["label"],
                        cx=float(r["c_map_x"]), cy=float(r["c_map_y"]),
                        dx=float(r["d_map_x"]), dy=float(r["d_map_y"]),
                        name=r["gazebo_label"], movable=r["movability"] == "1", free_sides=_free_sides(r))
            for r in csv.DictReader(fh)))
