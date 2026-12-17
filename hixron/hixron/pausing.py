"""Interrupts the way of the robot for a person, and takes it up again."""

from __future__ import annotations

import math

from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from .context import PERSONAL_M, Person
from .geometry import Pose2D

#: the robot is at a person if they are at most this much further away than the personal zone, in metres
NEAR_ENOUGH_M = 0.4
#: the robot explains from where it is if it has not reached the person after this time, in seconds
LONGEST_S = 20.0


class Pausing:

    def __init__(self, node: Node) -> None:
        self._navigate = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._cancel = node.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")
        #: name of the person the robot attends to
        self.person: str | None = None
        #: whether the robot is at the person, or as near as it can come
        self.arrived = False
        self._until = math.inf
        self._next: tuple[float, float, float] | None = None

    @property
    def waiting(self) -> bool:
        """Whether the robot gets a new goal as soon as Nav2 has ended the old one."""
        return self._next is not None

    def approach(self, robot: Pose2D, person: Person, now: float) -> None:
        """Take back the goal and drive to the edge of the personal zone of a person."""
        share = 1 - PERSONAL_M / max(person.distance, PERSONAL_M)
        yaw = math.atan2(person.y - robot.y, person.x - robot.x)
        self.person, self.arrived, self._until = person.name, False, now + LONGEST_S
        self._replace_goal((robot.x + share * (person.x - robot.x), robot.y + share * (person.y - robot.y), yaw))
        self.check(now, person.distance, True)

    def check(self, now: float, distance: float | None, busy: bool) -> None:
        """``distance`` is the one to the person, ``busy`` says whether Nav2 still has a goal."""
        if self.person is not None and not self.arrived and (
                now > self._until or distance is None or distance <= PERSONAL_M + NEAR_ENOUGH_M):
            self.arrived = True
            self._replace_goal(None)
        if self._next is not None and not busy:
            self._send(self._next)
            self._next = None

    def resume(self, goal: tuple[float, float, float] | None) -> None:
        """Drive on to the goal that was taken back, if there was one."""
        self.person, self.arrived = None, False
        self._replace_goal(goal)

    def _replace_goal(self, goal: tuple[float, float, float] | None) -> None:
        self._cancel.call_async(CancelGoal.Request())  # an empty request cancels every goal
        self._next = goal

    def _send(self, pose: tuple[float, float, float]) -> None:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self._navigate.send_goal_async(goal)
