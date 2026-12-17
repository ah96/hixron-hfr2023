"""Level 1: what to explain.

A target says what happened in the navigation, and whether it concerns the global plan
or the local one:

* a **failure**: the global planner finds no route, or the local planner finds no motion,
* a **deviation**: the robot takes another route than before, or its local plan leaves its route,
* **optimality**: why the chosen route, or the chosen motion, is better than another one.

While the robot follows its route, the explanation is trivial: it says just this.

``Navigation`` is told what the planners do, and remembers what there is to explain.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from .alternatives import Motion, MotionContrast, RouteContrast, compare_motions, compare_routes
from .deviation import DEVIATION_THRESHOLD_M, plan_deviation
from .geometry import Pose2D, arc_lengths
from .ontology import ObjectEntry
from .world import World

FAILURE, DEVIATION, OPTIMALITY, ON_ROUTE = "failure", "deviation", "optimality", "on_route"
GLOBAL, LOCAL = "global", "local"
#: the local plan leaves the route from this distance on, in metres ...
LOCAL_DEVIATION_M = 0.3
#: ... when it does so for this long, in seconds
LOCAL_DEVIATION_S = 0.6
#: a failure of the local planner is over when the robot has moved this far again, in metres
MOVES_AGAIN_M = 0.3
#: the driven way is kept as points at this distance, in metres
TRACK_STEP_M = 0.1
#: a deviation is over when the robot is this far past its cause, in metres
PASSED_M = 1.5


@dataclass(frozen=True)
class Target:
    """What is explained: the core of an explanation, not yet in a form for people."""

    kind: str
    scope: str
    #: the objects and people that caused it, as far as they are known
    causes: tuple[ObjectEntry, ...] = ()
    #: the route the robot has left, at a global deviation
    left_route: np.ndarray | None = None
    #: the comparison with what was not chosen, at an explanation of optimality
    contrast: RouteContrast | MotionContrast | None = None
    #: when it happened, in seconds
    since: float = 0.0
    #: whether the robot has completed the action that is explained. Otherwise only a part of it is known.
    complete: bool = True

    @property
    def key(self) -> tuple:
        """Two targets with the same key are the same event."""
        return self.kind, self.scope, self.since


class Navigation:
    """What the two planners of the robot have done so far."""

    def __init__(self, world: World) -> None:
        self.world = world
        self.route: np.ndarray | None = None
        self.motions: list[Motion] = []
        self.chosen_motion = 0
        #: whether the robot has a goal at the moment
        self.driving = False
        #: the way the robot has driven to its goal, when it is there
        self.completed: np.ndarray | None = None
        self.completed_at: float | None = None
        #: while the robot attends to a person, its motions have nothing to do with its goal
        self.paused = False
        self._events: list[Target] = []
        self._local_since: float | None = None
        #: the way it has driven so far
        self._track: list[tuple[float, float]] = []
        self._robot: Pose2D | None = None
        #: where the robot was when the local planner failed
        self._stuck_at: Pose2D | None = None

    # -- what the planners report ------------------------------------------

    def start(self) -> None:
        """The robot has a new goal."""
        self.driving, self.paused, self.route, self._track = True, False, None, []
        self._events.clear()
        self._local_since = None
        self.completed = self.completed_at = None

    def go_on(self) -> None:
        """The robot drives on to its goal, after it has attended to a person."""
        self.paused, self.route, self._local_since = False, None, None

    def stop(self) -> None:
        """The goal was taken back, and not to attend to a person."""
        self.driving = False
        self._finish()

    def arrive(self, now: float) -> None:
        self.driving = False
        self.completed, self.completed_at = np.array(self._track).reshape(-1, 2), now
        self._finish()

    def new_route(self, route: np.ndarray, now: float) -> None:
        """The global planner has found a route."""
        if self.paused or not self.driving:
            return
        previous, self.route = self.route, np.asarray(route, dtype=float).reshape(-1, 2)
        failure = self._ongoing(FAILURE, GLOBAL)
        if failure is not None:
            self._events.remove(failure)
            return
        if previous is None or plan_deviation(previous, self.route) <= DEVIATION_THRESHOLD_M:
            return
        causes = self.world.in_the_way(previous)
        if causes:
            self._events.append(Target(DEVIATION, GLOBAL, causes, left_route=previous, since=now, complete=False))

    def no_route(self, now: float) -> None:
        """The global planner has found no route."""
        self._fail(GLOBAL, now)

    def no_motion(self, now: float) -> None:
        """The local planner has found no motion along the route."""
        self._fail(LOCAL, now)

    def _fail(self, scope: str, now: float) -> None:
        ongoing = self._ongoing(FAILURE)
        if self.paused or not self.driving or (ongoing is not None and scope in (ongoing.scope, LOCAL)):
            return  # the planner tries again and again, which is one failure and not many
        if ongoing is not None:  # without a route, it does not matter any more that the robot cannot follow it
            self._events.remove(ongoing)
        causes = self.world.in_the_way(self.route) if self.route is not None else ()
        if scope == LOCAL:
            self._stuck_at = self._robot
            if not causes and self._robot is not None:
                causes = (self.world.nearest(self._robot.x, self._robot.y),)
        self._events.append(Target(FAILURE, scope, causes, since=now))

    def local_plan(self, plan: np.ndarray, robot: Pose2D, now: float) -> None:
        """The motion that the local planner has chosen, as a ``(N, 2)`` array in the map."""
        if self.route is None or self.paused or not self.driving or len(plan) == 0:
            return
        offsets = np.hypot(*(plan[:, None, :] - self.route[None, :, :]).transpose(2, 0, 1)).min(axis=1)
        if offsets.max() <= LOCAL_DEVIATION_M:
            self._local_since = None
            ongoing = self._ongoing(DEVIATION, LOCAL)
            if ongoing is not None:
                self._replace(ongoing, complete=True)
            return
        if self._local_since is None:
            self._local_since = now
        if now - self._local_since >= LOCAL_DEVIATION_S and self._ongoing(DEVIATION, LOCAL) is None:
            x, y = self.route[int(np.argmin(np.hypot(*(self.route - plan[int(np.argmax(offsets))]).T)))]
            self._events.append(Target(DEVIATION, LOCAL, (self.world.nearest(x, y),), since=now, complete=False))

    def local_candidates(self, motions: list[Motion], chosen: int) -> None:
        """All motions that the local planner has compared."""
        self.motions, self.chosen_motion = motions, chosen

    def robot_at(self, robot: Pose2D) -> None:
        """A failure of the local planner is over when the robot moves again, and a global deviation is
        complete when the robot has passed what caused it."""
        self._robot = robot
        if self.driving and (not self._track or math.dist(self._track[-1], (robot.x, robot.y)) >= TRACK_STEP_M):
            self._track.append((robot.x, robot.y))
        stuck = self._ongoing(FAILURE, LOCAL)
        if stuck is not None and (self._stuck_at is None or math.hypot(
                robot.x - self._stuck_at.x, robot.y - self._stuck_at.y) > MOVES_AGAIN_M):
            self._events.remove(stuck)
        failure = self._ongoing(FAILURE)
        if failure is not None and not failure.causes and self.route is not None:
            causes = self.world.in_the_way(self.route)  # what stopped the robot can be sensed a moment later
            if causes:
                self._replace(failure, causes=causes)
        event = self._ongoing(DEVIATION, GLOBAL)
        if event is None or self.route is None:
            return
        nearest = int(np.argmin(np.hypot(self.route[:, 0] - robot.x, self.route[:, 1] - robot.y)))
        beside = int(np.argmin([event.causes[0].distance(x, y) for x, y in self.route]))
        lengths = arc_lengths(self.route)
        if lengths[nearest] > lengths[beside] + PASSED_M:
            self._replace(event, complete=True)

    def _ongoing(self, kind: str, scope: str | None = None) -> Target | None:
        return next((e for e in reversed(self._events) if e.kind == kind and scope in (None, e.scope)
                     and (kind == FAILURE or not e.complete)), None)

    def _replace(self, event: Target, **changes) -> None:
        self._events[self._events.index(event)] = replace(event, **changes)

    def _finish(self) -> None:
        self._events = [replace(e, complete=True) for e in self._events if e.kind != FAILURE]

    # -- the choice of a target --------------------------------------------

    def is_over(self, target: Target) -> bool:
        """Whether the action that a target is about is finished."""
        if target.kind == FAILURE:
            return not any(e.key == target.key for e in self._events)
        if target.kind == DEVIATION:
            return not any(e.key == target.key and not e.complete for e in self._events)
        if target.kind == OPTIMALITY and target.scope == GLOBAL and self.completed is None:
            return not self.driving
        return True

    def choose(self) -> Target | None:
        """The target that follows from the situation, or ``None`` if there is nothing to explain.

        A failure goes first, then a deviation. The whole route is explained when it is completed.
        """
        for kind in (FAILURE, DEVIATION):
            event = self._ongoing(kind)
            if event is not None:
                return event
        if self.completed is not None:
            return self._route_optimality(self.completed, self.completed_at)
        return Target(ON_ROUTE, GLOBAL) if self.driving and self.route is not None else None

    def asked_for(self, kind: str | None, scope: str | None, robot: Pose2D, now: float) -> Target:
        """The target that a person has asked for. What they leave open follows from the situation."""
        if kind is None:
            return self.choose() or Target(ON_ROUTE, GLOBAL)
        if kind == OPTIMALITY:
            if scope == LOCAL:
                contrast = compare_motions(self.motions, self.chosen_motion)
                nearest = self.world.nearest(robot.x, robot.y)
                return Target(OPTIMALITY, LOCAL, (nearest,), contrast=contrast, since=now)
            route = self.route if self.route is not None else self.completed
            return self._route_optimality(route, now) if route is not None else Target(ON_ROUTE, GLOBAL)
        # an event that is over can still be asked for
        events = [e for e in self._events if e.kind == kind and scope in (None, e.scope)]
        if events:
            return events[-1]
        return self._ongoing(FAILURE) or Target(ON_ROUTE, GLOBAL)

    def _route_optimality(self, route: np.ndarray | None, since: float) -> Target:
        if route is None or len(route) < 2:
            return Target(ON_ROUTE, GLOBAL)
        return Target(OPTIMALITY, GLOBAL, contrast=compare_routes(route, self.world), since=since,
                      complete=self.completed is not None)
