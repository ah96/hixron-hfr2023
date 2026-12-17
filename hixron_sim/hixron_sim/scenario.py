"""Runs the office scenario: sends the robot to its goal, and plays the people in the office.

The scenario is a YAML file, see ``config/office.yaml``. The node waits until Nav2 and
HiXRoN are ready and sends the goal. When the robot comes near the point of an event, the
event happens: objects and people are moved in Gazebo, a person signals a need, or a
person asks something. HiXRoN may take back the goal to turn to a person and send it
again later, so what counts is where the robot is, and not what becomes of the first goal.
The node ends some seconds after that, and with it the launch file that started it.
"""

from __future__ import annotations

import json
import math
import sys

import rclpy
import yaml
from diagnostic_msgs.msg import KeyValue
from hixron.duration import NEED_FULFILLED
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

#: the robot is at its goal if it is at most this far from it, in metres
AT_GOAL_M = 0.35
#: and if it has turned to the direction of the goal up to this angle, in radians
AT_GOAL_RAD = 0.35
#: how long the node stays after the robot has arrived, for the explanation of the whole route, in seconds
AFTERWARDS_S = 8.0
#: a run that takes longer has failed, in seconds
LONGEST_S = 300.0


class Scenario(Node):

    def __init__(self) -> None:
        super().__init__("scenario")
        self.declare_parameter("scenario_file", "")
        with open(self.get_parameter("scenario_file").value) as fh:
            self.spec = yaml.safe_load(fh)
        self._waiting = list(self.spec["events"])
        #: what happens later, as pairs of a time and a function
        self._later: list[tuple[float, object]] = []
        #: the person who signals a need, and what they reply
        self._signal: dict | None = None
        self._reply: dict | None = None
        #: set when the run is over: whether the robot reached its goal
        self.reached: bool | None = None
        self._started: float | None = None
        self._arrived = False
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._set_pose = self.create_client(SetEntityPose, f"/world/{self.spec['world']}/set_pose")
        self._questions = self.create_publisher(String, "/questions", 10)
        self._signals = self.create_publisher(KeyValue, "/human_signals", 10)
        self.create_subscription(String, "/explanation", self._on_explanation, 10)
        self.create_timer(0.1, self._on_timer)
        self.create_timer(1.0, self._send_signal)

    def in_map(self, x: float, y: float) -> tuple[float, float]:
        """A point of the world in the map, whose origin is the start of the robot."""
        return x - self.spec["start"]["x"], y - self.spec["start"]["y"]

    def _robot(self) -> tuple[float, float, float] | None:
        """Position and direction of the robot in the map."""
        try:
            t = self._tf.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def _seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_timer(self) -> None:
        robot, now = self._robot(), self._seconds()
        if robot is None:
            return
        if self._started is None:
            if (self._navigate.server_is_ready() and self._set_pose.service_is_ready()
                    and self._questions.get_subscription_count() > 0):
                self._started = now
                self._send_goal()
            return
        for due in [d for d in self._later if d[0] <= now]:
            self._later.remove(due)
            due[1]()
        for event in list(self._waiting):
            x, y = self.in_map(event["at"]["x"], event["at"]["y"])
            if math.hypot(robot[0] - x, robot[1] - y) < event["at"]["radius"]:
                self._waiting.remove(event)
                self._happen(event, now)
        goal = self.in_map(self.spec["goal"]["x"], self.spec["goal"]["y"])
        turned = math.cos(robot[2] - self.spec["goal"]["yaw"]) > math.cos(AT_GOAL_RAD)
        if not self._arrived and turned and math.hypot(robot[0] - goal[0], robot[1] - goal[1]) < AT_GOAL_M:
            self._arrived = True
            self.get_logger().info("the robot reached its goal")
            self._later.append((now + AFTERWARDS_S, lambda: setattr(self, "reached", True)))
        elif not self._arrived and now - self._started > LONGEST_S:
            self.get_logger().error("the robot did not reach its goal in time")
            self.reached = False

    def _happen(self, event: dict, now: float) -> None:
        for name, to in event.get("move", {}).items():
            self._move(name, to)
            self.get_logger().info(f"{name} moves")
        if "leave" in event:
            leave = dict(event["leave"])
            self._later.append((now + leave.pop("after"), lambda: self._leave(leave)))
        for said in event.get("say", ()):
            self._later.append((now + said["after"], lambda text=said["text"]: self._say(text)))
        if "signal" in event:
            self._signal, self._reply = event["signal"], event.get("reply")
            self.get_logger().info(f"{self._signal['person']} signals a need: {self._signal['modality']}")

    def _leave(self, places: dict) -> None:
        for name, to in places.items():
            self._move(name, to)
            self.get_logger().info(f"{name} leaves")

    def _say(self, text: str) -> None:
        self.get_logger().info(f"somebody says: {text}")
        self._questions.publish(String(data=text))

    def _send_signal(self) -> None:
        if self._signal is not None:
            self._signals.publish(KeyValue(key=self._signal["person"], value=self._signal["modality"]))

    def _on_explanation(self, msg: String) -> None:
        """The person in need stops signalling when they receive an explanation, and replies if they are asked."""
        e = json.loads(msg.data)
        if self._signal is None or e["explanation"] != "begins" or e["recipient"] != self._signal["person"]:
            return
        reply, self._reply, self._signal = self._reply, None, None
        if reply is not None and e["duration"] == NEED_FULFILLED:
            self._later.append((self._seconds() + reply["after"], lambda: self._say(reply["text"])))

    def _send_goal(self) -> None:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.in_map(self.spec["goal"]["x"], self.spec["goal"]["y"])
        yaw = self.spec["goal"]["yaw"]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._navigate.send_goal_async(goal).add_done_callback(self._on_accepted)

    def _on_accepted(self, future) -> None:
        if future.result().accepted:
            self.get_logger().info("the robot drives to its goal")
        else:  # Nav2 answers before it is active
            self._started = None

    def _move(self, name: str, to: dict) -> None:
        request = SetEntityPose.Request(entity=Entity(name=name, type=Entity.MODEL))
        request.pose.position.x, request.pose.position.y = to["x"], to["y"]
        request.pose.orientation.z, request.pose.orientation.w = math.sin(to["yaw"] / 2), math.cos(to["yaw"] / 2)
        self._set_pose.call_async(request)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Scenario()
    try:
        while rclpy.ok() and node.reached is None:
            rclpy.spin_once(node, timeout_sec=1.0)
        rclpy.try_shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:  # the shutdown can come while the executor collects its work
        if rclpy.ok():
            raise
    sys.exit(0 if node.reached else 1)
