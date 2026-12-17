"""What the robot knows about the room: the objects and the people.

The class knows nothing of ROS. It is told about moved objects and moved people, and
answers what an explanation needs: the semantic map, what was moved into a route,
and the furniture along a route.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from .geometry import Pose2D
from .layer import LayerResult, explanation_layer
from .ontology import ALL_SIDES, ObjectEntry, Ontology
from .semantic_map import SemanticMapInfo, build_semantic_map

#: an object that is further than this from its known place has been moved, in metres
MOVED_M = 0.2
#: something that was moved is in the way of a route from this distance on, in metres
IN_THE_WAY_M = 0.6
#: a piece of furniture is named with a route that passes it within this distance ...
PASSED_M = 0.8
#: ... for at least this long, in metres
PASSED_LENGTH_M = 1.0
#: largest number of names with a route
ROUTE_NAMES = 3


class World:

    def __init__(self, ontology: Ontology, map_info: SemanticMapInfo) -> None:
        self.ontology = ontology
        self.map_info = map_info
        self.label_map = build_semantic_map(ontology, map_info)
        self._walls = frozenset(o.id for o in ontology if o.wall)
        #: ids of what was moved and has not been the cause of anything yet
        self._moved: set[int] = set()

    @property
    def people(self) -> list[ObjectEntry]:
        return [o for o in self.ontology if o.human]

    def place(self, name: str, xy: tuple[float, float]) -> ObjectEntry | None:
        """Take the sensed position of something. Returns it if it has been moved, otherwise ``None``."""
        found = self.ontology.by_name(name)
        if found is None or not (found.movable or found.human):
            return None
        if math.hypot(xy[0] - found.cx, xy[1] - found.cy) <= MOVED_M:
            return None
        moved = dataclasses.replace(found, cx=xy[0], cy=xy[1], free_sides=() if found.human else ALL_SIDES)
        self.ontology = Ontology(tuple(moved if o.id == found.id else o for o in self.ontology))
        if not found.human:
            self.label_map = build_semantic_map(self.ontology, self.map_info)
        self._moved.add(found.id)
        return moved

    def in_the_way(self, route: np.ndarray) -> tuple[ObjectEntry, ...]:
        """What was moved into a route, the nearest first. Each move is the cause of one event only."""
        distances = {i: min(self.ontology.by_id(i).distance(x, y) for x, y in route) for i in self._moved}
        causes = sorted((i for i, d in distances.items() if d <= IN_THE_WAY_M), key=distances.get)
        self._moved -= set(causes)
        return tuple(self.ontology.by_id(i) for i in causes)

    def nearest(self, x: float, y: float) -> ObjectEntry:
        """The nearest object or person. Near objects are the ones most likely to be obstacles."""
        return min((o for o in self.ontology if not o.wall), key=lambda o: o.distance(x, y))

    def passed(self, route: np.ndarray) -> list[ObjectEntry]:
        """The furniture along a route, in the order in which the robot passes it."""
        if len(route) < 2:
            return []
        steps = np.hypot(*np.diff(route, axis=0).T)
        near = []
        for o in self.ontology:
            if o.wall or o.human or o.movable:
                continue
            by = np.array([o.distance(x, y) <= PASSED_M for x, y in route[1:]])
            if steps[by].sum() >= PASSED_LENGTH_M:
                near.append((steps[by].sum(), int(np.argmax(by)), o))
        longest = sorted(near, key=lambda n: -n[0])[:ROUTE_NAMES]
        return [o for _, _, o in sorted(longest, key=lambda n: n[1])]

    def layer(self, robot: Pose2D, half_size: float, causes: frozenset[int] = frozenset()) -> LayerResult:
        """The visual explanation around the robot."""
        return explanation_layer(self.label_map, self.map_info, (robot.x, robot.y), half_size,
                                 wall_ids=self._walls, highlight_ids=causes)
