"""The ontology as a grid: every cell holds the id of the object on it, or 0.

People are not in the grid. They are drawn as exclamation marks instead.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from .ontology import ObjectEntry, Ontology


@dataclass(frozen=True)
class SemanticMapInfo:
    """Geometry of the grid, as stored in ``map_info.csv``."""

    #: side length of a cell, in metres
    resolution: float
    #: corner of the first cell in the map frame, in metres
    origin_x: float
    origin_y: float
    #: size in cells
    width: int
    height: int

    def shifted(self, dx: float, dy: float) -> SemanticMapInfo:
        """The same grid in a frame whose origin is moved by ``(-dx, -dy)``."""
        return replace(self, origin_x=self.origin_x + dx, origin_y=self.origin_y + dy)


def load_map_info(path: Path) -> SemanticMapInfo:
    with open(path, newline="") as fh:
        row = next(csv.DictReader(fh))
    return SemanticMapInfo(
        resolution=float(row["map_costmap_resolution"]),
        origin_x=float(row["map_costmap_origin_pos_x"]),
        origin_y=float(row["map_costmap_origin_pos_y"]),
        width=int(row["map_costmap_width"]),
        height=int(row["map_costmap_height"]),
    )


def _box_cells(obj: ObjectEntry, info: SemanticMapInfo) -> tuple[int, int, int, int]:
    """First and last-plus-one column and row of an object's box, clipped to the map."""
    col0 = int((obj.cx - 0.5 * obj.dx - info.origin_x) / info.resolution)
    col1 = int((obj.cx + 0.5 * obj.dx - info.origin_x) / info.resolution)
    row0 = int((obj.cy - 0.5 * obj.dy - info.origin_y) / info.resolution)
    row1 = int((obj.cy + 0.5 * obj.dy - info.origin_y) / info.resolution)
    return max(0, col0), min(info.width, col1 + 1), max(0, row0), min(info.height, row1 + 1)


def build_semantic_map(ontology: Ontology, info: SemanticMapInfo) -> np.ndarray:
    """Integer grid: 0 is free, the id of the object inside each object's box."""
    labels = np.zeros((info.height, info.width), dtype=np.int32)
    for obj in ontology:
        if obj.human:
            continue
        col0, col1, row0, row1 = _box_cells(obj, info)
        if col1 > col0 and row1 > row0:
            labels[row0:row1, col0:col1] = obj.id
    return labels
