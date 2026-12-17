"""From explanations to ROS messages for RViz: point clouds and markers."""

from __future__ import annotations

import math
import textwrap

import numpy as np
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from .layer import FREE_GREY, LayerResult
from .ontology import ObjectEntry
from .semantic_map import SemanticMapInfo

#: colours of the paths: the current one light blue, the one the robot left grey
CURRENT_PATH, LEFT_PATH = (0.043, 0.941, 1.0, 0.5), (0.85, 0.85, 0.85, 0.8)
WHITE, RED = (1.0, 1.0, 1.0, 1.0), (1.0, 0.0, 0.0, 1.0)
YELLOW, GREEN = (1.0, 1.0, 0.0, 1.0), (0.2, 0.9, 0.2, 1.0)
#: colour of a route or motion that was not chosen
OTHER_PATH = (1.0, 0.55, 0.0, 0.8)
#: heights above the floor, so that the layers do not hide each other, in metres
SEMANTIC_MAP_Z, LAYER_Z = 0.02, 0.06
#: letters per line of the textual explanation in RViz
TEXT_WIDTH = 32
#: direction of an arrow, by the side to which an object can be moved
_DIRECTION = {"r": (1, 0), "l": (-1, 0), "t": (0, 1), "b": (0, -1)}


def cloud(rgb: np.ndarray, info: SemanticMapInfo, header: Header, z: float) -> PointCloud2:
    """The cells of a coloured map that are not free, as a point cloud."""
    rows, cols = np.nonzero(np.any(rgb != FREE_GREY, axis=2))
    r, g, b = (rgb[rows, cols, i].astype(np.uint32) for i in range(3))
    points = np.empty(len(rows), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgba", "<u4")])
    points["x"] = info.origin_x + (cols + 0.5) * info.resolution
    points["y"] = info.origin_y + (rows + 0.5) * info.resolution
    points["z"] = z
    points["rgba"] = (255 << 24) | (r << 16) | (g << 8) | b
    msg = PointCloud2(header=header, height=1, width=len(points), point_step=points.itemsize,
                      row_step=points.nbytes, is_bigendian=False, is_dense=True)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=t, count=1) for i, (n, t) in enumerate(
        (("x", PointField.FLOAT32), ("y", PointField.FLOAT32), ("z", PointField.FLOAT32),
         ("rgba", PointField.UINT32)))]
    msg.data = points.tobytes()
    return msg


def _marker(header: Header, n: int, kind: int, scale: tuple[float, float, float],
            colour: tuple[float, float, float, float]) -> Marker:
    marker = Marker(header=header, ns="explanation", id=n, type=kind, action=Marker.ADD)
    marker.pose.orientation.w = 1.0
    marker.scale.x, marker.scale.y, marker.scale.z = scale
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = colour
    return marker


def _replacing(header: Header, markers: list[Marker]) -> MarkerArray:
    """An array that first removes what was drawn before."""
    return MarkerArray(markers=[Marker(header=header, ns="explanation", action=Marker.DELETEALL), *markers])


def nothing(header: Header) -> MarkerArray:
    """An array that only removes what was drawn before."""
    return _replacing(header, [])


def _arrow(header: Header, n: int, xy, yaw: float, scale, colour) -> Marker:
    marker = _marker(header, n, Marker.ARROW, scale, colour)
    marker.pose.position = Point(x=float(xy[0]), y=float(xy[1]), z=0.1)
    marker.pose.orientation.z, marker.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return marker


def path_markers(paths: list[tuple[np.ndarray, tuple]], header: Header) -> MarkerArray:
    """Paths with their colours, as lines."""
    markers = []
    for path, colour in paths:
        if path is not None and len(path) > 0:
            marker = _marker(header, len(markers) + 1, Marker.SPHERE_LIST, (0.1, 0.1, 0.1), colour)
            marker.points = [Point(x=float(x), y=float(y), z=0.1) for x, y in path]
            markers.append(marker)
    return _replacing(header, markers)


def goal_markers(goal: tuple[float, float, float] | None, header: Header) -> MarkerArray:
    """The goal of the navigation: a red arrow in the direction the robot will face."""
    if goal is None:
        return _replacing(header, [])
    return _replacing(header, [_arrow(header, 1, goal[:2], goal[2], (0.8, 0.06, 0.12), RED)])


def label_markers(objects: list[ObjectEntry], header: Header, red: frozenset[int] = frozenset()) -> MarkerArray:
    """The name of each object, above it."""
    markers = []
    for o in objects:
        marker = _marker(header, o.id, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.25), RED if o.id in red else WHITE)
        # the name of a person is below their exclamation mark
        marker.pose.position = Point(x=o.cx, y=o.cy - (0.45 if o.human else 0.0), z=0.5)
        marker.text = o.label
        markers.append(marker)
    return _replacing(header, markers)


def human_markers(people: list[ObjectEntry], header: Header, red: frozenset[int], visible: bool) -> MarkerArray:
    """An exclamation mark for each person. It blinks, so ``visible`` is false every other time."""
    markers = []
    for o in people if visible else []:
        marker = _marker(header, o.id, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.6), RED if o.id in red else YELLOW)
        marker.pose.position = Point(x=o.cx, y=o.cy, z=0.5)
        marker.text = "!"
        markers.append(marker)
    return _replacing(header, markers)


def arrow_markers(objects: list[ObjectEntry], layer: LayerResult, info: SemanticMapInfo, header: Header) -> MarkerArray:
    """Arrows to the sides to which the shown objects can be moved, in the colour of the object."""
    markers = []
    for o in objects:
        row = min(info.height - 1, max(0, int((o.cy - info.origin_y) / info.resolution)))
        col = min(info.width - 1, max(0, int((o.cx - info.origin_x) / info.resolution)))
        colour = (*(float(v) / 255 for v in layer.rgb[row, col]), 0.8)
        for side in o.free_sides:
            ux, uy = _DIRECTION[side]
            at = (o.cx + ux * (o.dx / 2 + 0.05), o.cy + uy * (o.dy / 2 + 0.05))
            markers.append(_arrow(header, len(markers) + 1, at, math.atan2(uy, ux), (0.25, 0.08, 0.08), colour))
    return _replacing(header, markers)


def text_marker(text: str, xy: tuple[float, float], header: Header) -> MarkerArray:
    """The textual explanation next to the robot, in short lines."""
    if not text:
        return _replacing(header, [])
    marker = _marker(header, 1, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.3), WHITE)
    marker.pose.position = Point(x=xy[0], y=xy[1] + 0.9, z=2.0)
    marker.text = "\n".join(textwrap.wrap(text, TEXT_WIDTH))
    return _replacing(header, [marker])


def light_marker(colour: tuple[float, float, float, float] | None, robot_frame: str) -> MarkerArray:
    """The light signal of the robot, as a disc below it that moves with it."""
    header = Header(frame_id=robot_frame)  # without a time, RViz uses the latest pose of the robot
    if colour is None:
        return _replacing(header, [])
    marker = _marker(header, 1, Marker.CYLINDER, (0.8, 0.8, 0.02), (*colour[:3], 0.6))
    marker.pose.position.z = 0.08
    marker.frame_locked = True
    return _replacing(header, [marker])
