"""Publishes where the movable objects and the people are in Gazebo.

The topic is ``/model_poses`` (``tf2_msgs/TFMessage``), with the name of the model as
``child_frame_id`` and positions in the coordinates of the world. It takes the
place of ``/gazebo/model_states`` of Gazebo Classic. The bridge of ros_gz can also
carry the poses, but it leaves out the names of the models.
"""

from __future__ import annotations

import os
import sys
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class ModelPoses(Node):

    def __init__(self) -> None:
        super().__init__("model_poses")
        self.declare_parameter("world", "office")
        self.declare_parameter("prefixes", ["chair_", "human_", "trash_bin_"])
        self.declare_parameter("period", 0.2)
        world = self.get_parameter("world").value
        self._prefixes = tuple(self.get_parameter("prefixes").value)
        self._lock = threading.Lock()
        self._latest: Pose_V | None = None
        self._publisher = self.create_publisher(TFMessage, "/model_poses", 1)
        self._gz = GzNode()
        if not self._gz.subscribe(Pose_V, f"/world/{world}/pose/info", self._on_poses):
            raise RuntimeError(f"no subscription to the poses of the world '{world}'")
        self.create_timer(self.get_parameter("period").value, self._on_timer)

    def _on_poses(self, msg: Pose_V) -> None:
        with self._lock:
            self._latest = msg

    def _on_timer(self) -> None:
        with self._lock:
            msg, self._latest = self._latest, None
        if msg is None:
            return
        out = TFMessage()
        stamp = self.get_clock().now().to_msg()
        for pose in msg.pose:
            if not pose.name.startswith(self._prefixes):
                continue
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "world", pose.name
            t.transform.translation.x, t.transform.translation.y = pose.position.x, pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation.x, t.transform.rotation.y = pose.orientation.x, pose.orientation.y
            t.transform.rotation.z, t.transform.rotation.w = pose.orientation.z, pose.orientation.w
            out.transforms.append(t)
        self._publisher.publish(out)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    try:
        rclpy.spin(ModelPoses())
        rclpy.try_shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:  # the shutdown can come while the executor collects its work
        if rclpy.ok():
            raise
    sys.stdout.flush()
    # gz.transport still delivers messages from its own threads while Python finalizes, which
    # ends in an abort. There is nothing left to clean up here.
    os._exit(0)
