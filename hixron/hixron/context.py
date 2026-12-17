"""The situation at one moment, on which all four levels decide.

It holds what the framework takes as input: the robot and its navigation, the room,
and the state of the people who may receive an explanation.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .geometry import Pose2D

#: zones around the robot in Hall's theory of social space: up to 1.2 m the personal zone, up to 3.6 m the social zone
PERSONAL_M, SOCIAL_M = 1.2, 3.6


@dataclass(frozen=True)
class Person:
    """A possible recipient of an explanation."""

    name: str
    x: float
    y: float
    #: distance to the robot, in metres
    distance: float
    #: whether the person faces the robot
    faces_robot: bool = False
    #: whether they need an explanation, see ``need``
    in_need: bool = False


@dataclass(frozen=True)
class Context:
    now: float
    robot: Pose2D
    people: tuple[Person, ...] = ()
    #: whether the robot has reached the person it approaches
    arrived: bool = False
    said: tuple = field(default=())

    def person(self, name: str | None) -> Person | None:
        return next((p for p in self.people if p.name == name), None)

    def nearest(self) -> Person | None:
        return min(self.people, key=lambda p: p.distance, default=None)
