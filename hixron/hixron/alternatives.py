"""What the robot could have done instead: other routes through the room, and other motions.

An explanation of optimality compares what was chosen with what was not. The other
routes are planned here, since a global planner only returns the best one. The
other motions come from the local planner, which rates many of them at each step.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .deviation import DEVIATION_THRESHOLD_M, plan_deviation
from .geometry import arc_lengths
from .ontology import ObjectEntry
from .world import World

#: radius of the robot with a small margin, in metres
ROBOT_RADIUS_M = 0.3
#: a route is made longer by this factor near an obstacle, falling to 1 at this distance from it, in metres
NEAR_FACTOR, NEAR_M = 3.0, 0.7
#: cells near a known route are more expensive by this factor, so that the next search finds another one
KNOWN_FACTOR, KNOWN_M = 4.0, 0.6
#: half side of the box that stands for a person, in metres
PERSON_M = 0.2
#: a route has to be shorter than another one by this to count as shorter, in metres
SHORTER_M = 0.3


@dataclass(frozen=True)
class RouteContrast:
    """A route compared with the best one that was not chosen."""

    chosen: np.ndarray
    #: the other route, or ``None`` if there is no other one
    other: np.ndarray | None
    #: names of the furniture along the other route
    other_passes: tuple[str, ...] = ()
    #: what blocks the other route
    blocked_by: tuple[ObjectEntry, ...] = ()
    #: how much longer the other route is, in metres
    longer_by: float = 0.0
    #: smallest distance to an obstacle of the chosen and of the other route, in metres
    clearance: tuple[float, float] = (0.0, 0.0)


@dataclass(frozen=True)
class Motion:
    """One motion that the local planner has rated. Lower ratings are better, negative ones mean forbidden."""

    forward: float
    turn: float
    total: float
    #: rating by criterion, already multiplied by the weight of the criterion
    scores: dict[str, float]
    poses: np.ndarray

    @property
    def forbidden(self) -> bool:
        return self.total < 0 or any(s < 0 for s in self.scores.values())


@dataclass(frozen=True)
class MotionContrast:
    """The chosen motion compared with one that a person may have expected."""

    chosen: Motion
    other: Motion
    #: the criterion that speaks most for the chosen motion
    criterion: str


def route_grid(world: World, obstacles: Iterable[ObjectEntry]) -> np.ndarray:
    """Distance of each cell to the nearest obstacle, in metres."""
    info = world.map_info
    blocked = np.zeros((info.height, info.width), dtype=bool)
    for o in obstacles:
        dx, dy = (PERSON_M, PERSON_M) if o.human else (o.dx / 2, o.dy / 2)
        rows = [int((v - info.origin_y) / info.resolution) for v in (o.cy - dy, o.cy + dy)]
        cols = [int((v - info.origin_x) / info.resolution) for v in (o.cx - dx, o.cx + dx)]
        blocked[max(0, rows[0]):max(0, rows[1] + 1), max(0, cols[0]):max(0, cols[1] + 1)] = True
    return distance_transform_edt(~blocked) * info.resolution


def _cells(points: np.ndarray, world: World) -> tuple[np.ndarray, np.ndarray]:
    info = world.map_info
    rows = np.clip(((points[:, 1] - info.origin_y) / info.resolution).astype(int), 0, info.height - 1)
    cols = np.clip(((points[:, 0] - info.origin_x) / info.resolution).astype(int), 0, info.width - 1)
    return rows, cols


def plan_route(world: World, distance: np.ndarray, start, goal, known: np.ndarray | None = None) -> np.ndarray | None:
    """The cheapest route between two points, or ``None``. ``known`` is a route to stay away from."""
    info = world.map_info
    (r0, r1), (c0, c1) = _cells(np.array([start, goal], dtype=float), world)
    free = distance >= ROBOT_RADIUS_M
    for r, c in ((r0, c0), (r1, c1)):  # the robot stands there, whatever the ontology says
        free[max(0, r - 5):r + 6, max(0, c - 5):c + 6] |= distance[max(0, r - 5):r + 6, max(0, c - 5):c + 6] > 0
        free[r, c] = True
    cost = 1 + (NEAR_FACTOR - 1) * np.clip((NEAR_M - distance) / (NEAR_M - ROBOT_RADIUS_M), 0, 1)
    if known is not None:
        near = np.ones_like(free)
        near[_cells(known, world)] = False
        cost = cost * np.where(distance_transform_edt(near) * info.resolution < KNOWN_M, KNOWN_FACTOR, 1)
    index = np.arange(free.size).reshape(free.shape)
    edges = []
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, info.height - dr), slice(max(0, -dc), info.width - max(0, dc)))
        b = (slice(dr, info.height), slice(max(0, dc), info.width - max(0, -dc)))
        both = free[a] & free[b]
        edges.append((index[a][both], index[b][both], math.hypot(dr, dc) * (cost[a][both] + cost[b][both]) / 2))
    i, j, w = (np.concatenate(part) for part in zip(*edges))
    graph = coo_matrix((w, (i, j)), shape=(free.size, free.size)).tocsr()
    _, before = dijkstra(graph, directed=False, indices=index[r0, c0], return_predecessors=True)
    cell, route = index[r1, c1], []
    while cell != index[r0, c0]:
        if before[cell] < 0:
            return None
        route.append(cell)
        cell = before[cell]
    rows, cols = np.divmod(np.array([*route, cell])[::-1], info.width)
    return np.column_stack((info.origin_x + (cols + 0.5) * info.resolution,
                            info.origin_y + (rows + 0.5) * info.resolution))


def compare_routes(chosen: np.ndarray, world: World) -> RouteContrast:
    """Compare a route with the best other one through the room.

    If a shorter one exists in the empty room, it is the other one, together with what blocks it
    now. Otherwise it is the best one that takes another way.
    """
    start, goal = chosen[0], chosen[-1]
    fixed = [o for o in world.ontology if not (o.movable or o.human)]
    present = route_grid(world, world.ontology)
    length = arc_lengths(chosen)[-1]

    def contrast(other: np.ndarray, blocked_by: tuple[ObjectEntry, ...] = ()) -> RouteContrast:
        clearance = tuple(float(present[_cells(r, world)].min()) for r in (chosen, other))
        return RouteContrast(chosen, other, tuple(o.label for o in world.passed(other)), blocked_by,
                             float(arc_lengths(other)[-1] - length), clearance)

    empty = plan_route(world, route_grid(world, fixed), start, goal)
    if (empty is not None and plan_deviation(empty, chosen) > DEVIATION_THRESHOLD_M
            and arc_lengths(empty)[-1] < length - SHORTER_M):
        blocking = tuple(o for o in world.ontology if (o.movable or o.human) and
                         min(o.distance(x, y) for x, y in empty[5:-5]) < ROBOT_RADIUS_M + (PERSON_M if o.human else 0))
        if blocking:
            return contrast(empty, blocking)
    other = plan_route(world, present, start, goal, known=chosen)
    if other is None or plan_deviation(other, chosen) <= DEVIATION_THRESHOLD_M:
        return RouteContrast(chosen, None)
    return contrast(other)


def compare_motions(motions: list[Motion], chosen: int) -> MotionContrast | None:
    """Compare the chosen motion with the one a person may have expected.

    This is to drive straight ahead as fast as possible. If the robot does so, it is the best
    motion that turns.
    """
    if not motions:
        return None
    best = motions[chosen]
    ahead = [m for m in motions if abs(m.turn) < 0.1 and m.forward > 0.05 and m is not best]
    turning = [m for m in motions if abs(m.turn) >= 0.3 and m.forward > 0.05 and m is not best]
    if (abs(best.turn) >= 0.1 or best.forward <= 0.05) and ahead:
        other = max(ahead, key=lambda m: m.forward)
    elif turning:
        other = min(turning, key=lambda m: math.inf if m.forbidden else m.total)
    else:
        return None
    forbidden = [name for name, score in other.scores.items() if score < 0]
    if forbidden:
        return MotionContrast(best, other, forbidden[0])
    gains = {name: score - best.scores.get(name, 0.0) for name, score in other.scores.items()}
    return MotionContrast(best, other, max(gains, key=gains.get)) if gains else None
