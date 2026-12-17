"""The node of HiXRoN. It gathers the situation, asks the framework, and carries out what it decides.

It listens to the navigation

* ``/plan`` and ``/compute_path_to_pose/_action/status``, the global planner of Nav2,
* ``/local_plan``, ``/evaluation`` and ``/follow_path/_action/status``, its local planner DWB,
* ``/navigate_to_pose/_action/status``, the goals of the robot,

to the room and the people

* ``/model_poses`` (``tf2_msgs/TFMessage``), the poses of objects and people, named as in the simulator,
* ``/human_signals`` (``diagnostic_msgs/KeyValue``), a person and ``gesture`` or ``tone``,
* ``/questions`` (``std_msgs/String``), what a person says,

and publishes each explanation

* ``/explanation`` (``std_msgs/String``), its decisions on all four levels as JSON, at its beginning and its end,
* ``/textual_explanation`` and ``/textual_explanation_marker``, the written words,
* ``/speech``, the spoken words,
* ``/explanation_layer``, ``/path_markers``, ``/goal_marker``, ``/movement_arrows``, ``/human_markers``, the picture,
* ``/head_pan`` (``std_msgs/Float64``) and ``/light_signal``, the expressive signals.

Everything is in the frame ``map``. The ontology and the simulator have their
origin elsewhere, at the point ``world_origin`` of the map.
"""

from __future__ import annotations

import json
import math
from pathlib import Path as FilePath

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import KeyValue
from dwb_msgs.msg import LocalPlanEvaluation
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64, Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from . import duration, messages, representation, timing
from .alternatives import Motion, MotionContrast, RouteContrast
from .context import Context, Person
from .dialogue import Utterance, understand
from .framework import Explanation, HiXRoN
from .geometry import Pose2D, normalize_angle, relative_angle
from .layer import FREE_GREY, OBJECT_GREY
from .need import NeedDetector
from .ontology import load_ontology
from .pausing import Pausing
from .representation import EXPRESSIVE, TEXTUAL, VERBAL, VISUAL
from .semantic_map import load_map_info
from .speech import Speaker
from .target import DEVIATION, FAILURE, Navigation
from .world import World

MAP_FRAME = "map"
#: half the side of the visual explanation: the middle of the social zone, in metres
WINDOW_M = 2.4
#: people nearer than this have a red exclamation mark, in metres
HUMAN_NEAR_M = 2.0
#: a person faces the robot if it is at most this far from the direction they look in
FACING = math.radians(25.0)
#: the written words are about twice this wide in RViz, and stay inside the room, in metres
HALF_TEXT_M = 2.7
#: the head looks at the person and at the cause in turn, for this long each, in seconds
LOOK_S = 2.0
#: the head turns at most this far to each side
HEAD_LIMIT = 1.2
LIGHTS = {FAILURE: messages.RED, DEVIATION: messages.YELLOW}
_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)


class HixronNode(Node):

    def __init__(self) -> None:
        super().__init__("hixron")
        office = FilePath(get_package_share_directory("hixron")) / "data" / "office"
        for name, default in (("ontology", str(office / "ontology.csv")), ("map_info", str(office / "map_info.csv")),
                              ("world_origin", [9.0, -9.0]), ("robot_frame", "base_footprint"),
                              ("goal_name", "my goal"), ("tick_period", 0.35), ("speech_command", "spd-say")):
            self.declare_parameter(name, default)
        when = self._choice("timing", timing.AUTO, timing.TIMINGS)
        how = representation.parse(self.declare_parameter("representation", representation.AUTO).value)
        how_long = self._choice("duration", duration.AUTO, duration.DURATIONS)

        self._shift = tuple(float(v) for v in self._value("world_origin"))
        self.world = World(load_ontology(FilePath(self._value("ontology"))).shifted(*self._shift),
                           load_map_info(FilePath(self._value("map_info"))).shifted(*self._shift))
        self.navigation = Navigation(self.world)
        self.framework = HiXRoN(self.navigation, self._value("goal_name"), when, how, how_long)
        self.needs = NeedDetector()
        self._speaker = Speaker(self._value("speech_command"))
        self._headings: dict[str, float] = {}
        self._said: list[Utterance] = []
        self._robot: Pose2D | None = None
        self._goal: tuple[float, float, float] | None = None
        #: the goals of each action that are known already
        self._seen: dict[str, dict[bytes, int]] = {}
        self._blink = False
        self._local_frame = MAP_FRAME

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_explanation = self.create_publisher(String, "/explanation", 10)
        self._pub_text = self.create_publisher(String, "/textual_explanation", 10)
        self._pub_speech = self.create_publisher(String, "/speech", 10)
        self._pub_head = self.create_publisher(Float64, "/head_pan", 1)
        self._pub_layer = self.create_publisher(PointCloud2, "/explanation_layer", 1)
        self._pub_map = self.create_publisher(PointCloud2, "/semantic_map", latched)
        self._pub_labels = self.create_publisher(MarkerArray, "/semantic_labels", latched)
        self._markers = {name: self.create_publisher(MarkerArray, name, 1) for name in (
            "/textual_explanation_marker", "/path_markers", "/goal_marker", "/movement_arrows", "/human_markers",
            "/light_signal")}

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._pausing = Pausing(self)
        self.create_subscription(Path, "/plan", self._on_route, 1)
        self.create_subscription(Path, "/local_plan", self._on_local_plan, 1)
        self.create_subscription(LocalPlanEvaluation, "/evaluation", self._on_evaluation, 1)
        for action, react in (("navigate_to_pose", self._on_goal), ("compute_path_to_pose", self._on_planner),
                              ("follow_path", self._on_controller)):
            self.create_subscription(GoalStatusArray, f"/{action}/_action/status",
                                     lambda msg, a=action, r=react: self._on_status(a, r, msg), latched)
        self.create_subscription(TFMessage, "/model_poses", self._on_models, 1)
        self.create_subscription(KeyValue, "/human_signals", self._on_signal, 10)
        self.create_subscription(String, "/questions", self._on_question, 10)
        self._publish_semantic_map()
        self.create_timer(float(self._value("tick_period")), self._on_tick)
        self.get_logger().info(f"when: {when}, how: {self.get_parameter('representation').value}, how long: {how_long}")
        if not self._speaker.available:
            self.get_logger().warning("the speech command is not installed, verbal explanations are only on /speech")

    def _value(self, name: str):
        return self.get_parameter(name).value

    def _choice(self, name: str, default: str, choices: tuple[str, ...]) -> str:
        value = self.declare_parameter(name, default).value
        if value not in choices:
            raise ValueError(f"parameter '{name}' is '{value}', but has to be one of {', '.join(choices)}")
        return value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # -- step 1: the navigation --------------------------------------------

    def _on_route(self, msg: Path) -> None:
        if not msg.poses:
            return
        if not self.navigation.paused:
            last = msg.poses[-1].pose
            self._goal = last.position.x, last.position.y, 2 * math.atan2(last.orientation.z, last.orientation.w)
        self.navigation.new_route(_points(p.pose for p in msg.poses), self._now())

    def _on_local_plan(self, msg: Path) -> None:
        points = self._in_map(_points(p.pose for p in msg.poses), msg.header.frame_id)
        if points is not None and self._robot is not None:
            self.navigation.local_plan(points, self._robot, self._now())

    def _on_evaluation(self, msg: LocalPlanEvaluation) -> None:
        motions = []
        for rated in msg.twists:
            velocity = rated.traj.velocity
            motions.append(Motion(velocity.x, velocity.theta, rated.total,
                                  {s.name: s.raw_score * s.scale for s in rated.scores}, _points(rated.traj.poses)))
        if motions:
            self.navigation.local_candidates(motions, msg.best_index)
            self._local_frame = msg.header.frame_id

    def _on_status(self, action: str, react, msg: GoalStatusArray) -> None:
        """Passes on what is new in the list of goals of an action.

        Nav2 sends a new goal for every new route and aborts the one before, so how a goal ended only
        counts if no other one is active.
        """
        goals = {bytes(s.goal_info.goal_id.uuid): s.status for s in msg.status_list}
        known = self._seen.get(action, {})
        self._seen[action] = goals
        active = any(status in _ACTIVE for status in goals.values())
        for goal, status in goals.items():
            if known.get(goal) != status and (status in _ACTIVE or not active):
                react(status)

    def _on_goal(self, status: int) -> None:
        if self.navigation.paused or self._pausing.waiting:
            return  # the robot drives to a person, or has taken back its goal for them
        if status in _ACTIVE and not self.navigation.driving:
            self.navigation.start()
        elif status == GoalStatus.STATUS_SUCCEEDED:
            self.navigation.arrive(self._now())
        elif status == GoalStatus.STATUS_CANCELED:
            self.navigation.stop()
        elif status == GoalStatus.STATUS_ABORTED:
            self.navigation.no_route(self._now())

    def _on_planner(self, status: int) -> None:
        if status == GoalStatus.STATUS_ABORTED:
            self.navigation.no_route(self._now())

    def _on_controller(self, status: int) -> None:
        if status == GoalStatus.STATUS_ABORTED:
            self.navigation.no_motion(self._now())

    # -- step 1: the room and the people -----------------------------------

    def _on_models(self, msg: TFMessage) -> None:
        moved = False
        for t in msg.transforms:
            xy = t.transform.translation.x + self._shift[0], t.transform.translation.y + self._shift[1]
            moved = self.world.place(t.child_frame_id, xy) is not None or moved
            self._headings[t.child_frame_id] = 2 * math.atan2(t.transform.rotation.z, t.transform.rotation.w)
        if moved:
            self._publish_semantic_map()

    def _on_signal(self, msg: KeyValue) -> None:
        self.needs.signal(msg.key, msg.value, self._now())

    def _on_question(self, msg: String) -> None:
        self.get_logger().info(f"heard: {msg.data}")
        self._said.append(understand(msg.data))

    def _situation(self, now: float) -> Context:
        robot, people = self._robot, []
        for o in self.world.people:
            towards_robot = math.atan2(robot.y - o.cy, robot.x - o.cx)
            heading = self._headings.get(o.name)
            faces = heading is not None and abs(normalize_angle(towards_robot - heading)) <= FACING
            people.append(Person(o.label, o.cx, o.cy, math.hypot(o.cx - robot.x, o.cy - robot.y), faces))
        self.needs.see(people, now)
        people = tuple(Person(p.name, p.x, p.y, p.distance, p.faces_robot, self.needs.in_need(p, now)) for p in people)
        said, self._said = tuple(self._said), []
        return Context(now, robot, people, self._pausing.arrived, said)

    # -- steps 2 to 7 ------------------------------------------------------

    def _on_tick(self) -> None:
        try:
            t = self._tf.lookup_transform(MAP_FRAME, self._value("robot_frame"), Time()).transform
        except TransformException:
            return
        now = self._now()
        self._robot = Pose2D(t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w))
        self.navigation.robot_at(self._robot)
        attended = next((o for o in self.world.people if o.label == self._pausing.person), None)
        self._pausing.check(now, math.hypot(attended.cx - self._robot.x, attended.cy - self._robot.y)
                            if attended is not None else None,
                            any(s in (*_ACTIVE, GoalStatus.STATUS_CANCELING)
                                for s in self._seen.get("navigate_to_pose", {}).values()))
        context = self._situation(now)
        step = self.framework.step(context)
        if step.ended is not None:
            self._end(step.ended)
        if step.approach is not None:
            person = context.person(step.approach)
            self.get_logger().info(f"the robot turns to {person.name}")
            self._pausing.approach(self._robot, person, now)
        if step.begun is not None:
            self._begin(step.begun)
        if step.resume:
            self.navigation.go_on()
            self._pausing.resume(self._goal if self.navigation.driving else None)
            if self.navigation.driving:
                self.get_logger().info("the robot goes on with its way")
        self._express(context)
        self._show(context)

    def _begin(self, e: Explanation) -> None:
        self._record("begins", e)
        self.get_logger().info(
            f"what: {e.target.kind}, {e.target.scope} | when: {e.occasion.timing}, for {e.occasion.recipient} | "
            f"how: {'+'.join(r for r in representation.REPRESENTATIONS if r in e.representations)} | "
            f"how long: {e.duration}")
        self.get_logger().info(f"explanation: {e.text}")
        if TEXTUAL in e.representations:
            self._pub_text.publish(String(data=e.text))
        if VERBAL in e.representations:
            self._pub_speech.publish(String(data=e.text))
            self._speaker.say(e.text.replace("_", " "))

    def _end(self, e: Explanation) -> None:
        self._record("ends", e)
        self._speaker.stop()
        if TEXTUAL in e.representations:
            self._pub_text.publish(String())
        if e.occasion.recipient is not None and (
                e.duration == duration.NEED_FULFILLED or e.occasion.timing == timing.HUMAN_IN_NEED):
            self.needs.fulfilled(e.occasion.recipient)

    def _record(self, what: str, e: Explanation) -> None:
        self._pub_explanation.publish(String(data=json.dumps({
            "time": round(self._now(), 2), "explanation": what, "target": e.target.kind, "scope": e.target.scope,
            "causes": [o.label for o in e.target.causes], "timing": e.occasion.timing,
            "recipient": e.occasion.recipient, "representation": sorted(e.representations), "duration": e.duration,
            "partial": e.partial, "detailed": e.detailed, "text": e.text})))

    # -- step 6: the interface ---------------------------------------------

    def _express(self, context: Context) -> None:
        """The head turns to the recipient and to the cause in turn. The light shows what the explanation is about."""
        e = self.framework.current
        if e is None or EXPRESSIVE not in e.representations:
            self._pub_head.publish(Float64(data=0.0))
            self._markers["/light_signal"].publish(messages.light_marker(None, self._value("robot_frame")))
            return
        person = context.person(e.occasion.recipient)
        looked_at = [(person.x, person.y)] if person is not None else []
        looked_at += [(o.cx, o.cy) for o in e.target.causes[:1]]
        angle = 0.0
        if looked_at:
            angle = relative_angle(self._robot, looked_at[int((context.now - e.since) / LOOK_S) % len(looked_at)])
        self._pub_head.publish(Float64(data=max(-HEAD_LIMIT, min(HEAD_LIMIT, angle))))
        colour = LIGHTS.get(e.target.kind, messages.GREEN)
        self._markers["/light_signal"].publish(messages.light_marker(colour, self._value("robot_frame")))

    def _show(self, context: Context) -> None:
        header, robot, e = self._header(), self._robot, self.framework.current
        words = e.text if e is not None and TEXTUAL in e.representations else ""
        room = self.world.map_info
        left, right = room.origin_x + HALF_TEXT_M, room.origin_x + room.width * room.resolution - HALF_TEXT_M
        place = max(left, min(right, robot.x)) if left < right else robot.x, robot.y
        self._markers["/textual_explanation_marker"].publish(messages.text_marker(words, place, header))
        causes = frozenset(o.id for o in e.target.causes) if e is not None and LIGHTS.get(e.target.kind) else frozenset()
        self._pub_labels.publish(messages.label_markers([o for o in self.world.ontology if not o.wall], header, causes))
        if e is None or VISUAL not in e.representations:
            nothing = np.full((1, 1, 3), FREE_GREY, dtype=np.uint8)
            self._pub_layer.publish(messages.cloud(nothing, self.world.map_info, header, messages.LAYER_Z))
            for name in ("/path_markers", "/goal_marker", "/movement_arrows", "/human_markers"):
                self._markers[name].publish(messages.nothing(header))
            return
        layer = self.world.layer(robot, WINDOW_M, causes)
        shown = layer.rgb.copy()
        shown[(shown == OBJECT_GREY).all(axis=2)] = FREE_GREY  # grey objects are in the semantic map already
        self._pub_layer.publish(messages.cloud(shown, self.world.map_info, header, messages.LAYER_Z))
        self._markers["/path_markers"].publish(messages.path_markers(self._paths(e), header))
        self._markers["/goal_marker"].publish(messages.goal_markers(self._goal, header))
        movable = [o for o in self.world.ontology if o.movable and not o.human and o.id in {*layer.object_ids, *causes}]
        self._markers["/movement_arrows"].publish(messages.arrow_markers(movable, layer, self.world.map_info, header))
        self._blink = not self._blink
        near = frozenset(o.id for o in self.world.people if context.person(o.label).distance < HUMAN_NEAR_M)
        self._markers["/human_markers"].publish(messages.human_markers(self.world.people, header, near, self._blink))

    def _paths(self, e: Explanation) -> list:
        """The route in blue, the one the robot left in grey, and what was not chosen in orange."""
        route, contrast = self.navigation.route, e.target.contrast
        if isinstance(contrast, RouteContrast):
            return [(contrast.other, messages.OTHER_PATH), (contrast.chosen, messages.CURRENT_PATH)]
        if isinstance(contrast, MotionContrast):
            other, chosen = (self._in_map(m.poses, self._local_frame) for m in (contrast.other, contrast.chosen))
            return [(other, messages.OTHER_PATH), (chosen, messages.CURRENT_PATH)]
        if route is not None and self._robot is not None:
            route = route[int(np.argmin(np.hypot(route[:, 0] - self._robot.x, route[:, 1] - self._robot.y))):]
        return [(e.target.left_route, messages.LEFT_PATH), (route, messages.CURRENT_PATH)]

    # -- output ------------------------------------------------------------

    def _in_map(self, points: np.ndarray, frame: str) -> np.ndarray | None:
        """Points of another frame in the map."""
        if frame in (MAP_FRAME, "") or len(points) == 0:
            return points
        try:
            t = self._tf.lookup_transform(MAP_FRAME, frame, Time()).transform
        except TransformException:
            return None
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        c, s = math.cos(yaw), math.sin(yaw)
        return points @ np.array([[c, s], [-s, c]]) + (t.translation.x, t.translation.y)

    def _publish_semantic_map(self) -> None:
        rgb = np.full(self.world.label_map.shape + (3,), FREE_GREY, dtype=np.uint8)
        rgb[self.world.label_map > 0] = OBJECT_GREY
        self._pub_map.publish(messages.cloud(rgb, self.world.map_info, self._header(), messages.SEMANTIC_MAP_Z))

    def _header(self) -> Header:
        return Header(frame_id=MAP_FRAME, stamp=self.get_clock().now().to_msg())


def _points(poses) -> np.ndarray:
    return np.array([(p.position.x, p.position.y) for p in poses], dtype=float).reshape(-1, 2)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    try:
        rclpy.spin(HixronNode())
        rclpy.try_shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:  # the shutdown can come while the executor collects its work
        if rclpy.ok():
            raise
